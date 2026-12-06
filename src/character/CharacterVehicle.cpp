// Character and cars: walking to a door, opening it, getting in, driving, getting out, bailing
// out of a moving car and pulling someone else out of theirs.
//
// While any of this goes on the character's root is not the capsule's: it is a frame in the
// car's own space, so the body stays glued to the car whatever the suspension does.
#include "character/Character.h"

#include "vehicle/Car.h"

namespace loco {

namespace {

// How long each step takes, seconds.
constexpr float kOpenTime   = 0.75f;
constexpr float kInTime     = 1.55f;
constexpr float kShutTime   = 0.60f;
constexpr float kOutTime    = 1.30f;
constexpr float kPullTime   = 0.80f;
constexpr float kBailSpeed  = 3.0f;   // m/s above which getting out is jumping out

float Ease(float t) { return SmoothStep01(t); }

// Where to stand to work a door: clear of the arc the door sweeps, facing the handle.
Xform StandFrame(const Car& car, int door) {
    const CarDoorInfo& info = car.model->doors[door];
    const CarPart&     part = car.model->parts[static_cast<size_t>(info.part)];
    float              side = part.centre.x > 0.0f ? 1.0f : -1.0f;
    bool               hingeFront = part.pivot.z > part.centre.z;
    float              trailing   = hingeFront ? part.centre.z - part.half.z : part.centre.z + part.half.z;
    glm::vec3          pos{side * (std::abs(info.handleOut.x) + 0.42f), 0.0f, trailing + (hingeFront ? -0.28f : 0.28f)};
    glm::vec3          to = Flatten(info.handleOut - pos);
    return {pos, YawQuat(YawOf(to))};
}

// The pack's car clips are saved with the car's front towards -Z and its middle at the origin, on
// the ground; the game's cars face +Z: half a turn about the vertical takes one onto the other.
const glm::quat kClipTurn = glm::angleAxis(kPi, glm::vec3(0.0f, 1.0f, 0.0f));
// The kinds of car the pack has clips for (animset "car_<kind>_<d|p>_<step>").
const char* const kCarKinds[] = {"std", "sports", "van"};
// A foot of a clip lower than this over the clip's floor is standing on it (an ankle on a flat foot
// is 9 cm up; a heel lifted, toes still down, about 14).
constexpr float kPlanted = 0.14f;

}  // namespace

// The seat a door leads to: the driver's if it is one of them (someone in it gets pulled out), else
// a free one.
int Character::SeatForDoor(const Car& car, int door) const {
    int pick = -1;
    for (int s = 0; s < car.SeatCount(); ++s) {
        const CarSeat& seat = car.model->seats[static_cast<size_t>(s)];
        if (seat.door != door) continue;
        if (seat.driver) return s;
        if (car.occupant[s] < 0 && pick < 0) pick = s;
    }
    return pick;
}

// Under the hips of a pose, on the floor of its space, facing as the chest does.
Xform Character::ClipGround(const Pose& pose) {
    const HumanoidMap& hm = sk_->Map();
    ComputeGlobals(*sk_, pose, warpGlobals_);
    const glm::vec3 hips = warpGlobals_[static_cast<size_t>(hm.hips)].pos;
    const glm::vec3 lr   = warpGlobals_[static_cast<size_t>(hm.clavicle[kLeft])].pos - warpGlobals_[static_cast<size_t>(hm.clavicle[kRight])].pos;
    return {glm::vec3(hips.x, 0.0f, hips.z), YawQuat(YawOf(glm::vec3(-lr.z, 0.0f, lr.x)))};
}

// The stretch of a clip over which a hand goes furthest across the car, in towards its middle or
// out from it: the hand that pulls a door open, or pulls it shut, or pushes it shut.
Character::CarHandSweep Character::FindHandSweep(const Clip& c, bool inward, int onlyHand, float until) {
    const HumanoidMap& hm = sk_->Map();
    const int          n  = std::max(2, static_cast<int>(std::ceil(c.duration * 30.0f)));
    std::vector<glm::vec3> at[2];
    Pose                   p;
    for (int i = 0; i <= n; ++i) {
        c.Sample(c.duration * static_cast<float>(i) / static_cast<float>(n), p, *sk_);
        ComputeGlobals(*sk_, p, warpGlobals_);
        for (int s = 0; s < 2; ++s) at[s].push_back(warpGlobals_[static_cast<size_t>(hm.hand[s])].pos);
    }
    CarHandSweep best;
    float        most = -1.0f;
    for (int s = 0; s < 2; ++s) {
        if (onlyHand >= 0 && s != onlyHand) continue;
        float run = 0.0f;
        int   from = 0;
        for (int i = 1; i <= n && c.duration * static_cast<float>(i) / static_cast<float>(n) <= until; ++i) {
            float d = std::abs(at[s][static_cast<size_t>(i - 1)].x) - std::abs(at[s][static_cast<size_t>(i)].x);
            if (!inward) d = -d;
            if (run <= 0.0f) run = 0.0f, from = i - 1;
            run += d;
            if (run > most) {
                most = run;
                best = {s, c.duration * static_cast<float>(from) / static_cast<float>(n), c.duration * static_cast<float>(i) / static_cast<float>(n),
                        at[s][static_cast<size_t>(from)], at[s][static_cast<size_t>(i)]};
            }
        }
    }
    return best;
}

// The clips for getting into that seat: the kind whose seat is nearest its height, on the same side.
bool Character::FindCarClips(const Car& car, int seat, CarClipSet& out) {
    out = CarClipSet{};
    if (!car.model || seat < 0 || seat >= car.SeatCount()) return false;
    const CarSeat&     st   = car.model->seats[static_cast<size_t>(seat)];
    const HumanoidMap& hm   = sk_->Map();
    const char         side = st.driver ? 'd' : 'p';
    const float        floor = car.def.spec.groundClearance + 0.08f + sk_->AnkleHeight(kLeft);  // the ankles on this car's floor
    float              best = 1e9f;
    Pose               p;
    for (const char* kind : kCarKinds) {
        auto get = [&](const char* step) { return anims_->Get(std::string("car_") + kind + "_" + side + "_" + step); };
        CarClipSet s;
        s.kind     = kind;
        s.open     = get("open");
        s.in       = get("in");
        s.closeIn  = get("close_in");
        s.sit      = get("sit");
        s.out      = get("out");
        s.closeOut = get("close_out");
        s.jumpOut  = get("jump_out");
        s.jack     = get("jack");
        s.jacked   = get("jacked");
        s.steerL   = get("steer_l");
        s.steerR   = get("steer_r");
        if (!s.Ok()) continue;
        s.in->Sample(s.in->duration, p, *sk_);
        ComputeGlobals(*sk_, p, warpGlobals_);
        s.seat = warpGlobals_[static_cast<size_t>(hm.hips)].pos;
        // (Its seat on the same side of the car as this one, once turned onto the car.)
        if (-s.seat.x * st.hip.x <= 0.0f) continue;
        // The nearest in the seat's height and the floor's together: an SUV's seat is nearer a van's,
        // but its floor is a car's (0.40 m; the van clip's is 0.63), and one gets in as into a car.
        const float clipFloor = std::min(warpGlobals_[static_cast<size_t>(hm.foot[kLeft])].pos.y, warpGlobals_[static_cast<size_t>(hm.foot[kRight])].pos.y);
        const float off       = std::abs(s.seat.y - st.hip.y) + std::abs(clipFloor - floor);
        if (off >= best) continue;
        best = off;
        out  = s;
    }
    if (!out.Ok()) return false;
    out.sit->Sample(0.0f, p, *sk_);
    ComputeGlobals(*sk_, p, warpGlobals_);
    out.sitHips = warpGlobals_[static_cast<size_t>(hm.hips)].pos;
    out.out->Sample(0.0f, p, *sk_);
    ComputeGlobals(*sk_, p, warpGlobals_);
    out.outHips = warpGlobals_[static_cast<size_t>(hm.hips)].pos;
    out.open->Sample(0.0f, p, *sk_);
    ComputeGlobals(*sk_, p, warpGlobals_);
    out.openHips = warpGlobals_[static_cast<size_t>(hm.hips)].pos;
    out.in->Sample(0.0f, p, *sk_);
    ComputeGlobals(*sk_, p, warpGlobals_);
    out.inX = std::abs(warpGlobals_[static_cast<size_t>(hm.hips)].pos.x);
    out.out->Sample(out.out->duration, p, *sk_);
    ComputeGlobals(*sk_, p, warpGlobals_);
    out.outX    = std::abs(warpGlobals_[static_cast<size_t>(hm.hips)].pos.x);
    out.pull    = FindHandSweep(*out.open, false);
    out.shutIn  = FindHandSweep(*out.closeIn, true);
    out.shutOut = FindHandSweep(*out.closeOut, true);
    // Getting out, the hand on the door's side (the one further out as it sits) opens it and
    // shoves it out, in the first half of the clip.
    out.out->Sample(0.0f, p, *sk_);
    ComputeGlobals(*sk_, p, warpGlobals_);
    const int doorHand = std::abs(warpGlobals_[static_cast<size_t>(hm.hand[kLeft])].pos.x) > std::abs(warpGlobals_[static_cast<size_t>(hm.hand[kRight])].pos.x) ? kLeft : kRight;
    out.push           = FindHandSweep(*out.out, false, doorHand, 0.5f * out.out->duration);
    return true;
}

// The clip's space laid onto the car's: turned half round, then moved so that the clip's door handle
// (where its hand takes it) is on this car's, the clip's floor on the ground (0), or so that its
// seat is on this car's seat (1), or part of the way between.
Xform Character::CarClipAnchor(const Car& car, float seatWeight, const glm::vec3& clipSeat) const {
    const CarSeat&     seat   = car.model->seats[static_cast<size_t>(carClipsSeat_)];
    const CarDoorInfo& door   = car.model->doors[static_cast<size_t>(carDoor_)];
    const glm::vec3    grip   = kClipTurn * carClips_.pull.p0;
    const glm::vec3    atDoor = {door.handleOut.x - grip.x, 0.0f, door.handleOut.z - grip.z};
    const glm::vec3    atSeat = seat.hip - kClipTurn * clipSeat;
    return {glm::mix(atDoor, atSeat, seatWeight), kClipTurn};
}

const char* ToString(CarPhase p) {
    switch (p) {
        case CarPhase::None: return "none";
        case CarPhase::Approach: return "approach";
        case CarPhase::OpenDoor: return "open door";
        case CarPhase::PullOut: return "pull out";
        case CarPhase::GetIn: return "get in";
        case CarPhase::ShutIn: return "shut door";
        case CarPhase::Seated: return "seated";
        case CarPhase::OpenOut: return "open door (inside)";
        case CarPhase::GetOut: return "get out";
        case CarPhase::ShutOut: return "shut door (outside)";
    }
    return "?";
}

bool Character::Driving() const {
    if (carPhase_ != CarPhase::Seated || car_ < 0) return false;
    const Car* car = host_->GetCar(car_);
    return car && carSeat_ >= 0 && car->model->seats[static_cast<size_t>(carSeat_)].driver;
}

void Character::SetCarPhase(CarPhase p) {
    carPhase_ = p;
    carT_     = 0.0f;
    TransitionNow(0.10f);
    carPrevRoot_ = carRoot_;
    carEaseNew_  = true;
}

// Looks for a car to get into and starts walking to its door. False when there is none in reach.
bool Character::StartEnterCar(float reach, int only) {
    int   bestCar = -1, bestDoor = -1;
    float best    = reach;
    for (int i = 0; i < host_->CarCount(); ++i) {
        Car* car = host_->GetCar(i);
        if (!car || !car->model) continue;
        if (only >= 0 && (i != only || car->occupant[0] >= 0)) continue;
        for (int d = 0; d < car->model->doorCount; ++d) {
            if (car->DoorPart(d) < 0) continue;
            // A seat this door leads to: an empty one, or the driver's (who can be pulled out).
            bool useful = false;
            for (int s = 0; s < car->SeatCount(); ++s) {
                const CarSeat& seat = car->model->seats[static_cast<size_t>(s)];
                if (seat.door == d && (car->occupant[s] < 0 || seat.driver)) useful = true;
            }
            if (!useful) continue;
            glm::vec3 stand = car->vehicle.ToWorld(StandFrame(*car, d).pos);
            float     dist  = glm::distance(Flatten(stand), Flatten(Position()));
            for (const auto& seat : car->model->seats) {
                if (seat.driver && seat.door == d) dist -= 4.0f;  // whoever asks for a car wants to drive it
            }
            if (dist < best) best = dist, bestCar = i, bestDoor = d;
        }
    }
    if (bestCar < 0) return false;
    car_      = bestCar;
    carDoor_  = bestDoor;
    carSeat_  = -1;
    carPhase_ = CarPhase::Approach;
    carT_     = 0.0f;
    // With the pack's clips the walk ends where the door's clip begins.
    const Car& car = *host_->GetCar(car_);
    carClipsSeat_  = SeatForDoor(car, carDoor_);
    carClipsOn_    = tuning.carClips && FindCarClips(car, carClipsSeat_, carClips_);
    if (carClipsOn_) {
        Pose p;
        carClips_.open->Sample(0.0f, p, *sk_);
        carStand_ = CarClipAnchor(car, 0.0f, carClips_.seat) * ClipGround(p);
    }
    return true;
}

// The walk to the door is ordinary locomotion with the stick taken over. Returns the input to use.
CharacterInput Character::ApproachCar(const CharacterInput& in, float dt) {
    Car* car = host_->GetCar(car_);
    if (!car || state_ == BodyState::Ragdoll || state_ == BodyState::Dead) {
        carPhase_ = CarPhase::None;
        car_      = -1;
        return in;
    }
    carT_ += dt;
    // Any push on the stick calls it off; so does a car that drives away or too long a walk.
    if ((glm::length(in.move) > 0.5f && carT_ > 0.25f) || carT_ > 8.0f || glm::length(car->vehicle.Velocity()) > 2.0f) {
        carPhase_ = CarPhase::None;
        car_      = -1;
        return in;
    }
    Xform     stand = carClipsOn_ ? carStand_ : StandFrame(*car, carDoor_);
    if (carClipsOn_) {
        // The clip's mark is closer to the door than the capsule can stand (a person leans in to a
        // handle): the walk ends a body's width out from it, and the clip's first moments take the
        // body the rest of the way (carEase_).
        const glm::vec3& handle = car->model->doors[static_cast<size_t>(carDoor_)].handleOut;
        const float      side   = handle.x > 0.0f ? 1.0f : -1.0f;
        stand.pos.x             = side * std::max(stand.pos.x * side, std::abs(handle.x) + Mover().Config().radius + 0.06f);
    }
    glm::vec3 goal  = car->vehicle.ToWorld(stand.pos);
    glm::vec3 to    = Flatten(goal - Position());
    float     dist  = glm::length(to);
    float     want  = YawOfQuat(car->vehicle.Origin().rot * stand.rot);
    CharacterInput out = in;
    out.sprint = out.crouch = out.aim = out.fire = out.jump = out.interact = false;
    if (dist > 0.12f) {
        // Jog while far, slow to a walk for the last metre so the stop is on the spot.
        out.move = to / dist * std::clamp(dist / 1.2f, 0.28f, 1.0f);
        out.walk = dist < 1.6f;
        // Round the corner of the car instead of walking into it: aim past the nearest end
        // when the door is on the far side.
        glm::vec3 me    = car->vehicle.ToCar(Position());
        bool      other = me.x * stand.pos.x < 0.0f && std::abs(me.x) < std::abs(stand.pos.x) + 0.2f;
        if (other || (std::abs(me.x) < std::abs(stand.pos.x) - 0.25f && std::abs(me.z - stand.pos.z) > 0.6f)) {
            float     end  = me.z > 0.0f ? car->model->boundsMax.z + 0.9f : car->model->boundsMin.z - 0.9f;
            glm::vec3 via  = car->vehicle.ToWorld({other ? me.x : stand.pos.x * 1.15f, 0.0f, other ? end : me.z});
            if (other && std::abs(me.z) > std::abs(end) - 0.3f) via = car->vehicle.ToWorld({stand.pos.x * 1.15f, 0.0f, end});
            glm::vec3 dir = Flatten(via - Position());
            if (glm::length(dir) > 0.2f) out.move = glm::normalize(dir);
            out.walk = false;
        }
        return out;
    }
    out.move = glm::vec3(0.0f);
    // On the spot: turn to the door, then start.
    float diff = AngleDiff(want, yaw_);
    // (Matched, the body is drawn to the facing's spring, simYaw_: both turn, or the turn here was
    // undone every tick and the door never opened.)
    const float turn = std::clamp(diff, -6.0f * dt, 6.0f * dt);
    yaw_             = WrapAngle(yaw_ + turn);
    simYaw_          = WrapAngle(simYaw_ + turn);
    if (std::abs(diff) < 0.12f && glm::length(Velocity()) < 0.25f && (state_ == BodyState::Locomotion || state_ == BodyState::Land)) BeginCarSequence();
    return out;
}

void Character::BeginCarSequence() {
    Car* car = host_->GetCar(car_);
    // Hands free: nobody climbs into a car carrying a crate.
    if (twoHand_ >= 0) ReleaseProp(twoHand_, glm::vec3(0.0f), glm::vec3(0.0f));
    for (int s = 0; s < 2; ++s) {
        if (item_[s] >= 0) ReleaseProp(item_[s], glm::vec3(0.0f), glm::vec3(0.0f));
    }
    if (equipped_ != WeaponKind::None) EquipNow(WeaponKind::None);
    drawT_      = -1.0f;
    equipGoal_  = WeaponKind::None;
    throwTime_  = -1.0f;
    EndReload();
    dryTime_    = -1.0f;
    reachProp_  = -1;
    reachTouch_ = false;
    sipT_       = -1.0f;
    crouched_   = false;
    // From here on the root is a frame in the car's space, starting exactly where we stand.
    carRoot_      = car->vehicle.Origin().Inverse() * World();
    carFrom_      = carRoot_;
    carWorld_     = World();
    carWorldOn_   = true;
    mover_.SetEnabled(false);
    SetState(BodyState::Vehicle);
    // Which seat: the driver's if this door leads to it, else a free one.
    carSeat_ = SeatForDoor(*car, carDoor_);
    if (carClipsOn_ && carSeat_ != carClipsSeat_) {
        carClipsSeat_ = carSeat_;
        carClipsOn_   = tuning.carClips && FindCarClips(*car, carSeat_, carClips_);
    }
    // The hand nearer the handle does the work (with the clips, the one the clip pulls with).
    glm::vec3 handle = World().Inverse().Apply(car->HandleWorld(carDoor_));
    carHand_         = handle.x > 0.0f ? kLeft : kRight;
    if (carClipsOn_) {
        carHand_  = static_cast<Side>(carClips_.pull.hand);
        carSeatW_ = 0.0f;
        carLockW_[0] = carLockW_[1] = 0.0f;
    }
    SetCarPhase(CarPhase::OpenDoor);
}

void Character::EnterCarNow(int carIndex, int seat) {
    MarkCut();
    Car* car = host_->GetCar(carIndex);
    if (!car || seat < 0 || seat >= car->SeatCount()) return;
    if (equipped_ != WeaponKind::None) EquipNow(WeaponKind::None);
    car_        = carIndex;
    carSeat_    = seat;
    carDoor_    = car->model->seats[static_cast<size_t>(seat)].door;
    carWorldOn_ = true;
    mover_.SetEnabled(false);
    SetState(BodyState::Vehicle);
    car->occupant[seat] = id_;
    carPhase_           = CarPhase::Seated;
    carT_               = 0.0f;
    seatFeet_           = 1.0f;
    carRoot_            = Xform{};
    carFrom_            = carRoot_;
    carClipsSeat_       = seat;
    carClipsOn_         = tuning.carClips && FindCarClips(*car, seat, carClips_);
    carSeatW_           = 1.0f;
    carEase_            = Xform{};
    carEaseNew_         = false;
    carLockW_[0] = carLockW_[1] = 0.0f;
    if (car->model->seats[static_cast<size_t>(seat)].driver) {
        car->vehicle.SetEngine(true);
        car->vehicle.SetParked(false);
    }
}

// The door's angle at which its handle (outside or inside) comes nearest a point, seen from above
// (car space), and how near that is.
static float DoorAngleNear(const Car& car, int door, const glm::vec3& p, bool inside, float& gap) {
    const CarDoorInfo& d  = car.model->doors[static_cast<size_t>(door)];
    const CarPart&     mp = car.model->parts[static_cast<size_t>(d.part)];
    const glm::vec3    h0 = inside ? d.handleIn : d.handleOut;
    float              best = 0.0f;
    gap                     = 1e9f;
    for (int i = 0; i <= 40; ++i) {
        const float     a = mp.openAngle * static_cast<float>(i) / 40.0f;
        const glm::vec3 h = mp.pivot + glm::angleAxis(a, mp.axis) * (h0 - mp.pivot);
        const float     g = glm::length(Flatten(h - p));
        if (g < gap) gap = g, best = a;
    }
    return best;
}

// Getting in and out with the pack's clips. Each step is the clip played as saved, in the car's space:
// held on the door handle while the door is worked from outside, on the seat once in, and slid from
// one to the other as the hips go across (`carSeatW_`), so that a car wider or narrower, higher or
// lower than the clip's has the hand on its handle and the hips on its seat. The door follows the
// hand that works it while that hand is on the handle's way.
bool Character::CarClipStep(Car& car, const CharacterInput& in, float dt, Pose& anim, glm::vec3& handGoal, float& handWant, bool& wheelHands) {
    const CarClipSet&  k         = carClips_;
    const CarDoorInfo& door      = car.model->doors[static_cast<size_t>(carDoor_)];
    const int          doorPart  = door.part;
    const CarPart&     doorModel = car.model->parts[static_cast<size_t>(doorPart)];
    LivePart&          doorLive  = car.body.Parts()[static_cast<size_t>(doorPart)];
    const bool         doorThere = doorLive.latch != LatchState::Detached;
    const bool         driver    = carSeat_ >= 0 && car.model->seats[static_cast<size_t>(carSeat_)].driver;
    const float        open      = doorModel.openAngle;
    const float        t         = carT_;
    // How much a hand is on the door over a stretch of a clip: in over `ease` before it starts,
    // out over `ease` after it ends.
    auto hold = [](float at, float t0, float t1, float ease) { return Saturate((at - (t0 - ease)) / ease) * (1.0f - Saturate((at - t1) / ease)); };
    const Clip* clip   = nullptr;
    float       ct     = t;
    glm::vec3   seat   = k.seat;  // the clip's hips on the car's seat, for this step
    int         doorGo = 0;       // the door follows the hand: +1 opening it, -1 shutting it
    bool        inside = false;   // ... by its inside handle
    float       go0 = 0.0f, go1 = 0.0f;  // ... over this stretch of the clip
    switch (carPhase_) {
        case CarPhase::OpenDoor: {
            clip      = k.open;
            carSeatW_ = 0.0f;
            carHand_  = static_cast<Side>(k.pull.hand);
            handGoal  = car.HandleWorld(carDoor_);
            // The hand takes the handle and pulls it out; then lets the door swing on.
            handWant = hold(t, k.pull.t0, k.pull.t0 + 0.6f * (k.pull.t1 - k.pull.t0), 0.15f);
            doorGo = 1, go0 = k.pull.t0 - 0.05f, go1 = k.pull.t1 + 0.1f;
            if (doorThere && doorLive.jammed && doorLive.latch == LatchState::Latched && t > k.pull.t0 + 0.5f) {
                // Bent shut: a tug, and it gives up.
                carWorld_ = car.vehicle.Origin() * carRoot_;
                LeaveCar(false);
                return false;
            }
            if (t >= clip->duration) {
                const int who = carSeat_ >= 0 ? car.occupant[carSeat_] : -1;
                if (carSeat_ < 0) {
                    carWorld_ = car.vehicle.Origin() * carRoot_;
                    LeaveCar(false);
                    return false;
                }
                if (who >= 0 && who != id_) {
                    if (Character* other = host_->GetCharacter(who)) {
                        glm::vec3 out = car.vehicle.Origin().rot * glm::vec3(carStand_.pos.x > 0.0f ? 1.0f : -1.0f, 0.3f, -0.4f);
                        other->EjectFromCar(out * 190.0f);
                    }
                    car.occupant[carSeat_] = -1;
                    SetCarPhase(CarPhase::PullOut);
                } else {
                    SetCarPhase(CarPhase::GetIn);
                }
                return CarClipStep(car, in, 0.0f, anim, handGoal, handWant, wheelHands);
            }
            break;
        }
        case CarPhase::PullOut: {
            // The follow-through of dragging someone out: a beat before climbing in, the reach after them.
            clip     = k.open;
            ct       = clip->duration;
            handGoal = car.vehicle.ToWorld(car.model->seats[static_cast<size_t>(carSeat_)].hip + glm::vec3(carStand_.pos.x > 0.0f ? 0.25f : -0.25f, 0.25f, 0.0f));
            handWant = std::sin(Saturate(t / kPullTime) * kPi);
            if (t >= kPullTime) {
                SetCarPhase(CarPhase::GetIn);
                return CarClipStep(car, in, 0.0f, anim, handGoal, handWant, wheelHands);
            }
            break;
        }
        case CarPhase::GetIn: {
            clip = k.in;
            if (t <= dt * 1.5f) {
                // Where the feet stood as it began (for whoever checks how they went in).
                const HumanoidMap& hm = sk_->Map();
                for (int f = 0; f < 2; ++f) stepFeet_[f] = carLockW_[f] > 0.5f ? carLock_[f] : carRoot_.Apply(globals_[static_cast<size_t>(hm.foot[f])].pos);
            }
            // A door the hand let go of swings on open; the body going in pushes it if it has not.
            if (doorThere && doorLive.angle < 0.75f * open) car.body.Drive(doorPart, open, 2.5f);
            else if (doorThere) car.body.Release(doorPart);
            if (t >= clip->duration) {
                car.occupant[carSeat_] = id_;
                if (driver) {
                    car.vehicle.SetEngine(true);
                    car.vehicle.SetParked(false);
                }
                if (doorThere) car.body.Release(doorPart);
                SetCarPhase(doorThere && doorLive.latch != LatchState::Latched ? CarPhase::ShutIn : CarPhase::Seated);
                return CarClipStep(car, in, 0.0f, anim, handGoal, handWant, wheelHands);
            }
            break;
        }
        case CarPhase::ShutIn: {
            clip      = k.closeIn;
            carSeatW_ = 1.0f;
            carHand_  = static_cast<Side>(k.shutIn.hand);
            handGoal  = car.HandleWorld(carDoor_, true);
            handWant  = hold(t, k.shutIn.t0, k.shutIn.t0 + 0.7f * (k.shutIn.t1 - k.shutIn.t0), 0.15f);
            doorGo = -1, inside = true, go0 = k.shutIn.t0 - 0.1f, go1 = k.shutIn.t1;
            wheelHands = driver && t > k.shutIn.t1;
            if (t >= clip->duration) {
                if (doorThere) car.body.Release(doorPart);
                SetCarPhase(CarPhase::Seated);
                return CarClipStep(car, in, 0.0f, anim, handGoal, handWant, wheelHands);
            }
            break;
        }
        case CarPhase::Seated:
        case CarPhase::OpenOut: {
            clip       = k.sit;
            ct         = upperTime_;
            seat       = k.sitHips;
            carSeatW_  = 1.0f;
            wheelHands = driver;
            if (in.vehicle && t > 0.3f) {
                const float speed = glm::length(car.vehicle.Velocity());
                if (speed > kBailSpeed) {
                    // Out of a moving car: open the door and go, rag doll and all.
                    if (doorThere) car.body.Unlatch(doorPart);
                    if (doorThere) doorLive.velocity = 4.0f;
                    glm::vec3 side = car.vehicle.Origin().rot * glm::vec3(car.model->seats[static_cast<size_t>(carSeat_)].hip.x > 0.0f ? 1.0f : -1.0f, 0.25f, 0.0f);
                    EjectFromCar(side * 130.0f);
                    return false;
                }
                if (driver) car.vehicle.SetInput({});
                // (The clip opens the door itself on the way out.)
                SetCarPhase(CarPhase::GetOut);
                return CarClipStep(car, in, 0.0f, anim, handGoal, handWant, wheelHands);
            }
            break;
        }
        case CarPhase::GetOut: {
            clip          = k.out;
            seat          = k.outHips;
            const float d = clip->duration;
            // The hand on the door's side shoves it open from inside as the body turns out.
            carHand_ = static_cast<Side>(k.push.hand);
            handGoal = car.HandleWorld(carDoor_, true);
            handWant = hold(t, k.push.t0, k.push.t1, 0.12f);
            doorGo = 1, inside = true, go0 = k.push.t0 - 0.05f, go1 = k.push.t1 + 0.1f;
            if (doorThere && doorLive.jammed && doorLive.latch == LatchState::Latched && t > k.push.t0) {
                // Jammed from a crash: shoulder it open. It will not latch again.
                doorLive.jammed = false;
                doorLive.damage = std::max(doorLive.damage, car.def.spec.crush.partLoose);
            }
            if (car.occupant[carSeat_] == id_ && t > 0.3f * d) {
                car.occupant[carSeat_] = -1;
                if (driver) {
                    car.vehicle.SetEngine(false);
                    car.vehicle.SetParked(true);
                }
            }
            if (t >= d) {
                if (doorThere) car.body.Release(doorPart);
                // Walking off right away leaves the door open, as people in a hurry do.
                const bool hurry = glm::length(in.move) > 0.5f;
                if (!doorThere || doorLive.latch == LatchState::Latched || hurry || doorLive.damage >= car.def.spec.crush.partLoose) {
                    carWorld_ = car.vehicle.Origin() * carRoot_;
                    LeaveCar(false);
                    return false;
                }
                SetCarPhase(CarPhase::ShutOut);
                return CarClipStep(car, in, 0.0f, anim, handGoal, handWant, wheelHands);
            }
            break;
        }
        case CarPhase::ShutOut: {
            clip      = k.closeOut;
            carSeatW_ = 0.0f;
            carHand_  = static_cast<Side>(k.shutOut.hand);
            handGoal  = car.HandleWorld(carDoor_);
            // Shutting it from outside is a push near the end of its swing.
            handWant = hold(t, k.shutOut.t0, k.shutOut.t1, 0.15f);
            doorGo = -1, go0 = k.shutOut.t0 - 0.1f, go1 = k.shutOut.t1 + 0.1f;
            if (t >= clip->duration) {
                if (doorThere) car.body.Release(doorPart);
                carWorld_ = car.vehicle.Origin() * carRoot_;
                LeaveCar(false);
                return false;
            }
            break;
        }
        default: clip = k.sit; break;
    }

    clip->Sample(clip->loop ? ct : std::min(ct, clip->duration), anim, *sk_);
    // At the wheel: leaning with it as it is turned.
    if (clip == k.sit && driver && k.steerL && k.steerR) {
        const float a = std::clamp(car.steeringWheelAngle / Radians(430.0f), -1.0f, 1.0f);
        if (std::abs(a) > 0.01f) {
            const Clip* lean = a > 0.0f ? k.steerL : k.steerR;
            lean->Sample(upperTime_, scratch2_, *sk_);
            BlendPose(anim, anim, scratch2_, std::abs(a));
        }
    }
    const Xform ground = ClipGround(anim);  // (and the clip's globals in warpGlobals_)
    if (carPhase_ == CarPhase::GetIn) carSeatW_ = SmoothStep01(Saturate((k.inX - std::abs(ground.pos.x)) / std::max(k.inX - std::abs(k.seat.x), 0.05f)));
    if (carPhase_ == CarPhase::GetOut) carSeatW_ = 1.0f - SmoothStep01(Saturate((std::abs(ground.pos.x) - std::abs(k.outHips.x)) / std::max(k.outX - std::abs(k.outHips.x), 0.05f)));
    const Xform anchor = CarClipAnchor(car, carSeatW_, seat);
    carFloor_          = anchor.pos.y;
    carRoot_ = anchor * ground;
    // A step from one clip's mark onto the next (the walk's end onto the first clip's; one clip's seat
    // onto another's), eased out over a moment rather than jumped.
    if (carEaseNew_) {
        carEase_    = carRoot_.Inverse() * carPrevRoot_;
        carEaseNew_ = false;
    }
    carRoot_ = carRoot_ * XformLerp(carEase_, Xform{}, Ease(Saturate(t / 0.35f)));
    // On the way out, the body ends where the walk to the door started from: clear of the car's side
    // by the capsule's width, as it goes on from there on foot. (Left where the clip's car had its
    // side, it stood with the capsule in this one's.)
    if (carPhase_ == CarPhase::GetOut || carPhase_ == CarPhase::ShutOut) {
        const float side  = door.handleOut.x > 0.0f ? 1.0f : -1.0f;
        const float clear = std::abs(door.handleOut.x) + Mover().Config().radius + 0.06f;
        const float w     = carPhase_ == CarPhase::GetOut ? 1.0f - carSeatW_ : 1.0f;
        carRoot_.pos.x    = side * std::max(carRoot_.pos.x * side, Lerp(carRoot_.pos.x * side, clear, w));
    }

    // The door goes with the hand that works it while that hand is on its handle's way (within a
    // hand's breadth of it): opened, never shut, by a hand that pulls it open, and the other way
    // round. Where the clip's hand is off its way (the clip's car is not this one), it is driven over
    // the same stretch.
    // The clip's own hand, its grip a palm's length past the wrist (car space).
    const HumanoidMap& hm   = sk_->Map();
    const glm::vec3    clipWrist = warpGlobals_[static_cast<size_t>(hm.hand[carHand_])].pos;
    const glm::vec3    clipGrip  = clipWrist + SafeNormalize(clipWrist - warpGlobals_[static_cast<size_t>(hm.lowerArm[carHand_])].pos, kFwd) * 0.08f;
    const glm::vec3    hand      = (carRoot_ * ground.Inverse()).Apply(clipGrip);
    if (doorGo != 0 && doorThere && !(doorLive.jammed && doorLive.latch == LatchState::Latched)) {
        float           gap  = 1e9f;
        const float     a    = DoorAngleNear(car, carDoor_, hand, inside, gap);
        const bool      on   = t >= go0 && t <= go1 && gap < 0.25f;
        if (on) car.body.Drive(doorPart, doorGo > 0 ? std::max(doorLive.angle, a) : std::min(doorLive.angle, a), 6.0f);
        else if (t > go0 && doorGo > 0) car.body.Drive(doorPart, open, open / std::max(0.3f, 1.5f * (go1 - go0)));
        else if (t > go0 + 0.1f && doorGo < 0) car.body.Drive(doorPart, 0.0f, open / std::max(0.2f, go1 - go0));
    }

    // The door moves after the bodies each tick: the hand goes where the handle will be at the end
    // of this one, not where it was (at 6 rad/s, 9 cm a tick a metre out from the hinge).
    if (doorThere && handWant > 0.0f && carPhase_ != CarPhase::PullOut) {
        float next = doorLive.latch == LatchState::Latched ? 0.0f : doorLive.angle;
        if (doorLive.driven && doorLive.latch != LatchState::Latched) next += std::clamp(doorLive.target - next, -doorLive.driveSpeed * dt, doorLive.driveSpeed * dt);
        const glm::vec3 h0 = inside ? door.handleIn : door.handleOut;
        handGoal           = car.vehicle.ToWorld(doorModel.pivot + glm::angleAxis(next, doorModel.axis) * (h0 - doorModel.pivot));
    }
    // The hand takes hold where the clip brings it near the handle (within 30 cm: all of it; from
    // 55 cm: none), so that what the arm does is the clip's but for the last of the reach. (This
    // car's handle is not where the clip's car had it: from the seat, 20-40 cm off.)
    if (handWant > 0.0f && carPhase_ != CarPhase::PullOut) handWant *= 1.0f - SmoothStep01(Saturate((glm::distance(hand, car.vehicle.ToCar(handGoal)) - 0.30f) / 0.25f));
    // The pose on that root instead of the clip's floor. The root bone itself stays as every other
    // clip has it (at rest under the body): its children carry the clip's placement. (Left where the
    // clip has it, at the car's middle, the root was 1.3 m from the hips and turned with the clip;
    // easing from a walk into it, the inertializer eased root and hips apart and the body slid half a
    // metre off the door and back.)
    const int   root  = sk_->Root();
    const Xform rest  = (*sk_)[root].bindLocal;
    const Xform delta = rest.Inverse() * ground.Inverse() * anim.local[static_cast<size_t>(root)];
    for (int b = 0; b < sk_->Count(); ++b) {
        if ((*sk_)[b].parent == root) anim.local[static_cast<size_t>(b)] = delta * anim.local[static_cast<size_t>(b)];
    }
    anim.local[static_cast<size_t>(root)] = rest;
    return true;
}

// Getting in and out with the clips: a foot that the clip has standing on its floor stands on the
// ground, where it was put down, while the clip slides from the door to the seat around it.
void Character::CarClipFeet(Car& car, float dt) {
    const HumanoidMap& hm = sk_->Map();
    const bool working = carPhase_ == CarPhase::OpenDoor || carPhase_ == CarPhase::PullOut || carPhase_ == CarPhase::GetIn || carPhase_ == CarPhase::GetOut ||
                         carPhase_ == CarPhase::ShutOut;
    const float floor = carFloor_;  // the clip's floor, car space
    const Xform toBody = carRoot_.Inverse();
    for (int f = 0; f < 2; ++f) {
        const glm::vec3 inCar   = carRoot_.Apply(globals_[static_cast<size_t>(hm.foot[f])].pos);
        const float     h       = inCar.y - floor;
        const bool      planted = working && h < kPlanted;
        // On at once where it is put down; let go of over a moment as it lifts. (Put down on the
        // clip's floor where that is not the ground, a car higher or lower than the clip's, it
        // goes on down or up to the ground at a foot's pace.)
        if (planted && carLockW_[f] <= 0.0f) carLock_[f] = inCar;
        carLockW_[f] = planted ? 1.0f : std::max(0.0f, carLockW_[f] - 8.0f * dt);
        if (planted) carLock_[f].y += std::clamp(h - carLock_[f].y, -1.2f * dt, 1.2f * dt);
        if (carLockW_[f] <= 0.001f) continue;
        const glm::vec3 target = toBody.Apply(carLock_[f]);
        const glm::vec3 pole   = CurrentPole(globals_, hm.thigh[f], hm.calf[f], hm.foot[f], kFwd);
        SolveTwoBone(*sk_, pose_, globals_, hm.thigh[f], hm.calf[f], hm.foot[f], target, pole, carLockW_[f]);
    }
}

// Back on foot at the root's current place.
void Character::LeaveCar(bool keepMoving) {
    Car*  car = host_->GetCar(car_);
    Xform w   = carWorld_;
    if (car && carSeat_ >= 0 && car->occupant[carSeat_] == id_) {
        car->occupant[carSeat_] = -1;
        if (car->model->seats[static_cast<size_t>(carSeat_)].driver) {
            car->vehicle.SetInput({});
            car->vehicle.SetEngine(false);
            car->vehicle.SetParked(!keepMoving);
        }
    }
    carWorldOn_ = false;
    yaw_        = YawOfQuat(w.rot);
    mover_.SetEnabled(true);
    mover_.Teleport(w.pos);
    visualOffsetY_ = 0.0f;
    carPhase_      = CarPhase::None;
    car_ = carDoor_ = carSeat_ = -1;
    handOnDoor_                = 0.0f;
    simVel_ = simAcc_ = glm::vec3(0.0f);
    // The blend back to walking starts from what was on screen (hand on the door, knees bent
    // to reach it), not from the clip underneath it.
    if (carShownCount_ >= 2) {
        prevPose_     = carShown_;
        prevPrevPose_ = carShownPrev_;
    }
    carShownCount_ = 0;
    seatFeet_      = 0.0f;
    // Foot locks and the pelvis offset are from before the car: start them afresh here.
    for (auto& f : foot_) f = FootState{};
    pelvisOffset_ = pelvisVel_ = 0.0f;
    yawVel_                    = 0.0f;
    SetState(BodyState::Locomotion);
    TransitionNow(0.14f);
}

void Character::FollowCar() {
    if (state_ != BodyState::Vehicle || !carWorldOn_) return;
    if (Car* car = host_->GetCar(car_)) carWorld_ = car->vehicle.Origin() * carRoot_;
}

void Character::EjectFromCar(const glm::vec3& impulse) {
    if (state_ != BodyState::Vehicle) return;
    Car*      car = host_->GetCar(car_);
    glm::vec3 v   = car ? car->vehicle.Velocity() : glm::vec3(0.0f);
    // Out through the door side, a step clear of the car.
    if (car && carDoor_ >= 0) {
        Xform stand = StandFrame(*car, carDoor_);
        carWorld_   = car->vehicle.Origin() * Xform{{stand.pos.x * 0.92f, 0.0f, stand.pos.z + 0.45f}, stand.rot};
        carWorld_.pos.y = std::max(carWorld_.pos.y, car->vehicle.Origin().pos.y);
    }
    LeaveCar(glm::length(v) > 1.0f);
    ForceRagdoll(impulse);
    ragdoll_.ApplyImpulseAll(v);
}

void Character::UpdateVehicle(const CharacterInput& in, float dt) {
    Car* car = host_->GetCar(car_);
    if (!car) {
        LeaveCar(false);
        return;
    }
    const HumanoidMap& hm   = sk_->Map();
    const CarDoorInfo& door = car->model->doors[carDoor_];
    const int          doorPart = door.part;
    const CarPart&     doorModel = car->model->parts[static_cast<size_t>(doorPart)];
    LivePart&          doorLive  = car->body.Parts()[static_cast<size_t>(doorPart)];
    const bool         doorThere = doorLive.latch != LatchState::Detached;
    const Xform        stand     = StandFrame(*car, carDoor_);
    const Clip *idle = anims_->Get(idleSlot_), *sitIn = anims_->Get("sit_enter"), *sitOut = anims_->Get("sit_exit");
    const Clip *drive = anims_->Get("drive"), *sit = anims_->Get("sit_idle");
    const bool  driver = carSeat_ >= 0 && car->model->seats[static_cast<size_t>(carSeat_)].driver;
    const Clip* seated = driver && drive ? drive : (sit ? sit : drive);
    carT_ += dt;
    upperTime_ += dt;

    Pose& anim = scratch_;
    auto  standing = [&](Pose& out) {
        if (idle) idle->Sample(upperTime_, out, *sk_);
        else out = prevPose_;
    };
    auto sitting = [&](Pose& out) {
        if (seated) seated->Sample(upperTime_, out, *sk_);
        else standing(out);
    };
    // Root of the seated body: the pose's hips on the seat's hip point, facing the way the car does.
    auto seatRoot = [&](const Pose& pose) {
        std::vector<Xform>& g = warpGlobals_;
        ComputeGlobals(*sk_, pose, g);
        glm::vec3 hips = g[static_cast<size_t>(hm.hips)].pos;
        const CarSeat& seat = car->model->seats[static_cast<size_t>(carSeat_)];
        // A low bucket seat leans the whole body back, about the hips.
        glm::quat lean = glm::angleAxis(-seat.recline, glm::vec3(1.0f, 0.0f, 0.0f));
        return Xform{seat.hip - lean * hips, lean};
    };

    glm::vec3 handGoal(0.0f);   // world
    float     handWant = 0.0f;  // 0..1: how much the working hand is on the door
    bool      wheelHands = false;

    if (carClipsOn_) {
        if (!CarClipStep(*car, in, dt, anim, handGoal, handWant, wheelHands)) return;
    } else switch (carPhase_) {
        case CarPhase::OpenDoor: {
            // Settle onto the mark, reach for the handle, pull the door open.
            float t  = carT_ / kOpenTime;
            carRoot_ = XformLerp(carFrom_, stand, Ease(Saturate(carT_ / 0.3f)));
            standing(anim);
            handGoal = car->HandleWorld(carDoor_);
            // The hand unlatches the door and starts it moving, then lets it swing: the handle of
            // a long door ends up more than an arm away.
            handWant = Saturate(carT_ / 0.22f) * (1.0f - Saturate((doorLive.angle / doorModel.openAngle - 0.22f) / 0.15f));
            if (doorThere && carT_ > 0.24f) {
                if (doorLive.jammed && doorLive.latch == LatchState::Latched) {
                    // Bent shut. Give it a tug, then give up.
                    if (carT_ > 0.75f) {
                        carWorld_ = car->vehicle.Origin() * carRoot_;
                        LeaveCar(false);
                        return;
                    }
                } else {
                    car->body.Drive(doorPart, doorModel.openAngle, doorModel.openAngle / (kOpenTime - 0.30f));
                }
            }
            if (t >= 1.0f) {
                if (doorThere) car->body.Release(doorPart);
                int who = carSeat_ >= 0 ? car->occupant[carSeat_] : -1;
                if (carSeat_ < 0) {
                    carWorld_ = car->vehicle.Origin() * carRoot_;
                    LeaveCar(false);
                    return;
                }
                if (who >= 0 && who != id_) {
                    // Someone is in that seat: out they come.
                    if (Character* other = host_->GetCharacter(who)) {
                        glm::vec3 out = car->vehicle.Origin().rot * glm::vec3(stand.pos.x > 0.0f ? 1.0f : -1.0f, 0.3f, -0.4f);
                        other->EjectFromCar(out * 190.0f);
                    }
                    car->occupant[carSeat_] = -1;
                    SetCarPhase(CarPhase::PullOut);
                } else {
                    SetCarPhase(CarPhase::GetIn);
                    carFrom_ = carRoot_;
                }
            }
            break;
        }
        case CarPhase::PullOut: {
            // The follow-through of dragging someone out: a beat before climbing in.
            standing(anim);
            handGoal = car->vehicle.ToWorld(car->model->seats[static_cast<size_t>(carSeat_)].hip + glm::vec3(stand.pos.x > 0.0f ? 0.25f : -0.25f, 0.25f, 0.0f));
            handWant = std::sin(Saturate(carT_ / kPullTime) * kPi);
            if (carT_ >= kPullTime) {
                SetCarPhase(CarPhase::GetIn);
                carFrom_ = carRoot_;
            }
            break;
        }
        case CarPhase::GetIn: {
            // Getting in, as a person does it (it was the body slid from the door to the seat, legs
            // hanging): the leg nearer the car goes in first, onto the car's floor; the body turns,
            // ducks under the roof and comes down and across onto the seat with the other foot still
            // on the ground; then that leg is drawn in after it. The feet are placed further down
            // ("Getting in and out: the feet"); here, the body's own path.
            float t = Saturate(carT_ / kInTime);
            Pose& a = scratch2_;
            standing(a);
            if (sitIn) sitIn->Sample(t * sitIn->duration, a, *sk_);
            sitting(anim);
            Xform seat = seatRoot(anim);
            BlendPose(anim, a, anim, Ease(Saturate((t - 0.28f) / 0.50f)));
            if (carT_ <= dt * 1.5f) {
                for (int f = 0; f < 2; ++f) stepFeet_[f] = carFrom_.Apply(globals_[static_cast<size_t>(hm.foot[f])].pos);
            }
            glm::vec3 p;
            // A lean towards the car as the first leg goes in, then across; down once it is half in.
            p.x = Lerp(carFrom_.pos.x, seat.pos.x, 0.18f * Ease(Saturate(t / 0.30f)) + 0.82f * Ease(Saturate((t - 0.26f) / 0.46f)));
            p.z = Lerp(carFrom_.pos.z, seat.pos.z, Ease(Saturate((t - 0.05f) / 0.70f)));
            p.y = Lerp(carFrom_.pos.y, seat.pos.y, Ease(Saturate((t - 0.24f) / 0.50f)));
            carRoot_ = {p, NLerp(carFrom_.rot, seat.rot, Ease(Saturate(t / 0.62f)))};
            if (t >= 1.0f) {
                car->occupant[carSeat_] = id_;
                if (driver) {
                    car->vehicle.SetEngine(true);
                    car->vehicle.SetParked(false);
                }
                SetCarPhase(doorThere && doorLive.latch != LatchState::Latched ? CarPhase::ShutIn : CarPhase::Seated);
            }
            break;
        }
        case CarPhase::ShutIn: {
            sitting(anim);
            // From the seat, the door is worked with the hand on its side.
            carHand_ = door.handleIn.x > car->model->seats[static_cast<size_t>(carSeat_)].hip.x ? kLeft : kRight;
            carRoot_ = seatRoot(anim);
            float t  = carT_ / kShutTime;
            handGoal = car->HandleWorld(carDoor_, true);
            handWant = std::sin(Saturate(t) * kPi) * 0.9f;
            // A door that is still swinging or broken loose is pulled as far as it goes.
            if (doorThere && carT_ > 0.12f) car->body.Drive(doorPart, 0.0f, doorModel.openAngle / (kShutTime - 0.2f));
            if (t >= 1.0f) {
                if (doorThere) car->body.Release(doorPart);
                SetCarPhase(CarPhase::Seated);
            }
            wheelHands = driver;
            break;
        }
        case CarPhase::Seated: {
            sitting(anim);
            carRoot_   = seatRoot(anim);
            wheelHands = driver;
            if (in.vehicle && carT_ > 0.3f) {
                float speed = glm::length(car->vehicle.Velocity());
                if (speed > kBailSpeed) {
                    // Out of a moving car: open the door and go, rag doll and all.
                    if (doorThere) car->body.Unlatch(doorPart);
                    if (doorThere) doorLive.velocity = 4.0f;
                    glm::vec3 side = car->vehicle.Origin().rot * glm::vec3(stand.pos.x > 0.0f ? 1.0f : -1.0f, 0.25f, 0.0f);
                    EjectFromCar(side * 130.0f);
                    return;
                }
                SetCarPhase(doorThere && doorLive.latch == LatchState::Latched ? CarPhase::OpenOut : CarPhase::GetOut);
                carFrom_ = carRoot_;
                if (driver) car->vehicle.SetInput({});
            }
            break;
        }
        case CarPhase::OpenOut: {
            sitting(anim);
            // From the seat, the door is worked with the hand on its side.
            carHand_ = door.handleIn.x > car->model->seats[static_cast<size_t>(carSeat_)].hip.x ? kLeft : kRight;
            carRoot_ = seatRoot(anim);
            float t  = carT_ / (kOpenTime * 0.8f);
            handGoal = car->HandleWorld(carDoor_, true);
            handWant = Saturate(carT_ / 0.18f) * (1.0f - Saturate((t - 0.8f) / 0.2f));
            if (carT_ > 0.18f) {
                if (doorLive.jammed && doorLive.latch == LatchState::Latched) {
                    // Jammed from a crash: shoulder it open. It will not latch again.
                    doorLive.jammed = false;
                    doorLive.damage = std::max(doorLive.damage, car->def.spec.crush.partLoose);
                }
                car->body.Drive(doorPart, doorModel.openAngle, doorModel.openAngle / (kOpenTime * 0.8f - 0.2f));
            }
            if (t >= 1.0f) {
                car->body.Release(doorPart);
                SetCarPhase(CarPhase::GetOut);
                carFrom_ = carRoot_;
            }
            break;
        }
        case CarPhase::GetOut: {
            float t = Saturate(carT_ / kOutTime), e = Ease(t);
            Pose& a = scratch2_;
            standing(a);
            if (sitOut) sitOut->Sample(t * sitOut->duration, a, *sk_);
            sitting(anim);
            BlendPose(anim, anim, a, Ease(Saturate(t / 0.5f)));
            Pose& up = scratch2_;
            standing(up);
            BlendPose(anim, anim, up, Ease(Saturate((t - 0.7f) / 0.3f)));
            // Out the way we came in: up and out first, then onto the mark, facing away from the car.
            Xform     out{stand.pos, stand.rot * YawQuat(kPi)};
            if (carT_ <= dt * 1.5f) {
                for (int f = 0; f < 2; ++f) {
                    stepFeet_[f]   = out.Apply(sk_->operator[](hm.foot[f]).bindGlobal.pos);
                    stepFeet_[f].y = out.pos.y + sk_->AnkleHeight(f == 0 ? kLeft : kRight);
                }
            }
            glm::vec3 p;
            p.x = Lerp(carFrom_.pos.x, out.pos.x, Ease(Saturate((t - 0.15f) / 0.85f)));
            p.z = Lerp(carFrom_.pos.z, out.pos.z, Ease(Saturate(t / 0.9f)));
            p.y = Lerp(carFrom_.pos.y, out.pos.y, Ease(Saturate(t / 0.6f))) + 0.07f * std::sin(t * kPi);
            carRoot_ = {p, NLerp(carFrom_.rot, out.rot, Ease(Saturate((t - 0.2f) / 0.8f)))};
            if (car->occupant[carSeat_] == id_ && t > 0.3f) {
                car->occupant[carSeat_] = -1;
                if (driver) {
                    car->vehicle.SetEngine(false);
                    car->vehicle.SetParked(true);
                }
            }
            if (t >= 1.0f) {
                // Walking off right away leaves the door open, as people in a hurry do.
                bool hurry = glm::length(in.move) > 0.5f;
                if (!doorThere || doorLive.latch == LatchState::Latched || hurry || doorLive.damage >= car->def.spec.crush.partLoose) {
                    carWorld_ = car->vehicle.Origin() * carRoot_;
                    LeaveCar(false);
                    return;
                }
                SetCarPhase(CarPhase::ShutOut);
                carFrom_ = carRoot_;
                // Turn back to the door to push it shut.
                glm::vec3 handle = (car->vehicle.Origin() * carRoot_).Inverse().Apply(car->HandleWorld(carDoor_));
                carHand_         = handle.x > 0.0f ? kLeft : kRight;
            }
            break;
        }
        case CarPhase::ShutOut: {
            standing(anim);
            float t  = carT_ / kShutTime;
            carRoot_ = {carFrom_.pos, NLerp(carFrom_.rot, stand.rot, Ease(Saturate(carT_ / 0.3f)))};
            handGoal = car->HandleWorld(carDoor_);
            // Shutting it from outside is a push near the end of its swing.
            handWant = Saturate(carT_ / 0.15f) * Saturate(1.0f - (doorLive.angle / doorModel.openAngle - 0.3f) / 0.2f) * (1.0f - Saturate((t - 0.85f) / 0.15f));
            if (carT_ > 0.2f) car->body.Drive(doorPart, 0.0f, doorModel.openAngle / (kShutTime - 0.28f));
            if (t >= 1.0f) {
                car->body.Release(doorPart);
                carWorld_ = car->vehicle.Origin() * carRoot_;
                LeaveCar(false);
                return;
            }
            break;
        }
        default: break;
    }

    carWorld_ = car->vehicle.Origin() * carRoot_;

    if (pendingTransition_ > 0.0f) {
        inertial_.Transition(prevPose_, prevPrevPose_, anim, dt, pendingTransition_);
        pendingTransition_ = 0.0f;
    }
    inertial_.Apply(anim, dt);
    prevPrevPose_ = prevPose_;
    prevPose_     = anim;
    pose_         = anim;
    ComputeGlobals(*sk_, pose_, globals_);

    // A seat that leans the body back does not lean the head with it: the eyes stay on the road.
    {
        glm::vec3 up   = carRoot_.rot * kUp;
        float     back = std::atan2(-up.z, up.y);
        if (std::abs(back) > 0.01f && std::abs(up.x) < 0.3f && !hm.neckChain.empty()) {
            int n = static_cast<int>(hm.neckChain.size());
            for (int i = 0; i < n; ++i) {
                int       b      = hm.neckChain[static_cast<size_t>(i)];
                glm::quat global = globals_[static_cast<size_t>(b)].rot;
                glm::quat turn   = glm::angleAxis(back * 0.85f / static_cast<float>(n), glm::vec3(1.0f, 0.0f, 0.0f));
                pose_.local[static_cast<size_t>(b)].rot = glm::normalize(pose_.local[static_cast<size_t>(b)].rot * (glm::conjugate(global) * turn * global));
                ComputeGlobals(*sk_, pose_, globals_);
            }
        }
    }

    // Hands: on the door handle while working the door, on the wheel while driving.
    const Xform inv = carWorld_.Inverse();
    handOnDoor_ += (handWant - handOnDoor_) * Damp(18.0f, dt);
    metrics_.carHandError = 0.0f;
    if (handOnDoor_ > 0.01f) {
        int       s      = carHand_;
        glm::vec3 target = inv.Apply(handGoal);
        // A car's door handle is at hip height or lower: standing straight the hand does not get
        // there. Bend the knees and lean into it by as much as the reach is short.
        bool standingUp = carPhase_ == CarPhase::OpenDoor || carPhase_ == CarPhase::ShutOut || carPhase_ == CarPhase::PullOut;
        float reach = 1.0f;
        {
            float     arm   = glm::distance(sk_->operator[](hm.upperArm[s]).bindGlobal.pos, sk_->operator[](hm.lowerArm[s]).bindGlobal.pos) +
                              glm::distance(sk_->operator[](hm.lowerArm[s]).bindGlobal.pos, sk_->operator[](hm.hand[s]).bindGlobal.pos);
            glm::vec3 shoulder = globals_[static_cast<size_t>(hm.upperArm[s])].pos;
            float     shortBy  = std::max(0.0f, glm::distance(shoulder, target) - arm * 0.88f) * handOnDoor_;
            if (shortBy > 0.005f) {
                // Seated, only the trunk can go after the handle.
                float     drop = standingUp ? std::min(shortBy * 0.75f, 0.36f) : 0.0f;
                float     lean = std::min(shortBy * 2.8f, standingUp ? 1.0f : 0.5f);
                // No use leaning after a handle that is out of reach anyway.
                if (!standingUp) lean *= 1.0f - Saturate((shortBy - 0.25f) / 0.15f);
                glm::vec3 foot[2] = {globals_[static_cast<size_t>(hm.foot[kLeft])].pos, globals_[static_cast<size_t>(hm.foot[kRight])].pos};
                glm::quat footRot[2] = {globals_[static_cast<size_t>(hm.foot[kLeft])].rot, globals_[static_cast<size_t>(hm.foot[kRight])].rot};
                pose_.local[static_cast<size_t>(hm.hips)].pos.y -= drop;
                // Lean towards the handle: each spine bone takes its share, turned about the
                // horizontal axis square to the reach.
                glm::vec3 flat = SafeNormalize(Flatten(target - shoulder), kFwd);
                glm::vec3 axis = glm::cross(kUp, flat);
                int       n    = static_cast<int>(hm.spineChain.size());
                for (int i = 0; i < n; ++i) {
                    ComputeGlobals(*sk_, pose_, globals_);
                    int       b      = hm.spineChain[static_cast<size_t>(i)];
                    glm::quat global = globals_[static_cast<size_t>(b)].rot;
                    glm::quat turn   = glm::angleAxis(lean / static_cast<float>(n), axis);
                    pose_.local[static_cast<size_t>(b)].rot = glm::normalize(pose_.local[static_cast<size_t>(b)].rot * (glm::conjugate(global) * turn * global));
                }
                ComputeGlobals(*sk_, pose_, globals_);
                for (int f = 0; f < 2 && standingUp; ++f) {
                    glm::vec3 pole = CurrentPole(globals_, hm.thigh[f], hm.calf[f], hm.foot[f], kFwd);
                    SolveTwoBone(*sk_, pose_, globals_, hm.thigh[f], hm.calf[f], hm.foot[f], foot[f], pole, 1.0f, &footRot[f]);
                }
            }
            // A handle the arm cannot get to (a door swung wide, seen from the seat) is let go
            // of, instead of pointed at.
            float gap = glm::distance(globals_[static_cast<size_t>(hm.upperArm[s])].pos, target) - arm - 0.06f;
            reach     = 1.0f - Saturate(gap / 0.12f);
        }
        carHandReach_ = reach;
        // The grip point sits a palm's length past the wrist, along the forearm as it will be: the
        // arm solved once to find where the elbow goes, then for real. (Along the forearm as the
        // clip had it, an arm turned far from the clip's missed the handle by up to 16 cm.)
        glm::vec3 pole  = CurrentPole(globals_, hm.upperArm[s], hm.lowerArm[s], hm.hand[s], glm::vec3(s == kLeft ? 1.0f : -1.0f, -0.4f, -0.5f));
        glm::vec3 wrist = target - SafeNormalize(target - globals_[static_cast<size_t>(hm.lowerArm[s])].pos, kFwd) * 0.08f;
        if (carClipsOn_) {
            const int        bones[3] = {hm.upperArm[s], hm.lowerArm[s], hm.hand[s]};
            Xform            keepLocal[3];
            for (int i = 0; i < 3; ++i) keepLocal[i] = pose_.local[static_cast<size_t>(bones[i])];
            const std::vector<Xform> keepGlobals = globals_;
            for (int pass = 0; pass < 2; ++pass) {
                SolveTwoBone(*sk_, pose_, globals_, hm.upperArm[s], hm.lowerArm[s], hm.hand[s], wrist, pole, 1.0f);
                wrist = target - SafeNormalize(target - globals_[static_cast<size_t>(hm.lowerArm[s])].pos, kFwd) * 0.08f;
                for (int i = 0; i < 3; ++i) pose_.local[static_cast<size_t>(bones[i])] = keepLocal[i];
                globals_ = keepGlobals;
            }
        }
        SolveTwoBone(*sk_, pose_, globals_, hm.upperArm[s], hm.lowerArm[s], hm.hand[s], wrist, pole, handOnDoor_ * reach);
        // Judged only once the hand has arrived (the weight eases in over a fifth of a second).
        if (handWant > 0.95f && handOnDoor_ > 0.97f && reach > 0.99f) metrics_.carHandError = glm::distance(globals_[static_cast<size_t>(hm.hand[s])].pos, wrist);
    }
    wheelGrip_ += ((wheelHands ? 1.0f : 0.0f) - wheelGrip_) * Damp(10.0f, dt);
    metrics_.carWheelError = 0.0f;
    if (wheelGrip_ > 0.01f) {
        const CarPart* wheel = nullptr;
        for (const auto& p : car->model->parts) {
            if (p.kind == PartKind::SteeringWheel) wheel = &p;
        }
        if (wheel) {
            // Hands at ten to two on the rim, turning with it (up to a third of a turn: past
            // that a driver shuffles, and so do these).
            // The rim points turn exactly as the wheel's mesh does (same angle about the same
            // axis), whichever way the model's axis happens to point.
            glm::quat spin = glm::angleAxis(std::clamp(-car->steeringWheelAngle, -2.1f, 2.1f), wheel->axis);
            // The frame of the wheel as the driver sees it: axis towards the driver.
            glm::vec3 axis = SafeNormalize(wheel->axis, glm::vec3(0.0f, 0.0f, -1.0f));
            if (glm::dot(axis, car->model->seats[static_cast<size_t>(carSeat_)].hip - wheel->pivot) < 0.0f) axis = -axis;
            glm::vec3 right = SafeNormalize(glm::cross(kUp, axis), glm::vec3(-1.0f, 0.0f, 0.0f));  // the car's right, in the wheel's plane
            glm::vec3 upR   = glm::cross(axis, right);
            glm::vec3 target[2];
            for (int s = 0; s < 2; ++s) {
                float a = s == kLeft ? Radians(145.0f) : Radians(35.0f);
                // The wrist sits a little behind the rim, on the driver's side of it.
                glm::vec3 rim = wheel->pivot + spin * ((right * std::cos(a) + upR * std::sin(a)) * (car->model->steeringRadius * 0.95f)) + axis * 0.03f;
                target[s]     = inv.Apply(car->vehicle.ToWorld(rim));
            }
            // A wheel further than the arms reach from the seat back: the driver sits up to it,
            // the trunk coming forward by as much as the reach is short (and the head staying level).
            const glm::vec3 across(1.0f, 0.0f, 0.0f);
            auto            turnChain = [&](const std::vector<int>& chain, float angle) {
                int n = static_cast<int>(chain.size());
                for (int i = 0; i < n; ++i) {
                    int       b      = chain[static_cast<size_t>(i)];
                    glm::quat global = globals_[static_cast<size_t>(b)].rot;
                    glm::quat turn   = glm::angleAxis(angle / static_cast<float>(n), across);
                    pose_.local[static_cast<size_t>(b)].rot = glm::normalize(pose_.local[static_cast<size_t>(b)].rot * (glm::conjugate(global) * turn * global));
                    ComputeGlobals(*sk_, pose_, globals_);
                }
            };
            // A few rounds: how far a lean carries the shoulders depends on the pose.
            float leant = 0.0f;
            for (int round = 0; round < 3; ++round) {
                float shortBy = 0.0f;
                for (int s = 0; s < 2; ++s) {
                    float arm = glm::distance(sk_->operator[](hm.upperArm[s]).bindGlobal.pos, sk_->operator[](hm.lowerArm[s]).bindGlobal.pos) +
                                glm::distance(sk_->operator[](hm.lowerArm[s]).bindGlobal.pos, sk_->operator[](hm.hand[s]).bindGlobal.pos);
                    shortBy   = std::max(shortBy, glm::distance(globals_[static_cast<size_t>(hm.upperArm[s])].pos, target[s]) - arm * 0.95f);
                }
                // (Not while a hand holds the door: turning the trunk after the wheel took that hand off
                // the handle, 5 cm and more, as a driver let go of the wheel to get out.)
                float lean = std::min(shortBy * 2.2f * wheelGrip_ * (1.0f - Saturate(handOnDoor_ * 1.25f)), 0.7f - leant);
                if (lean < 0.004f) break;
                turnChain(hm.spineChain, lean);
                turnChain(hm.neckChain, -lean * 0.8f);
                leant += lean;
            }
            for (int s = 0; s < 2; ++s) {
                // The hand busy with the door comes back to the wheel as it lets go of the handle.
                float     grip = wheelGrip_ * (s == carHand_ ? 1.0f - Saturate(handOnDoor_ * 1.25f) : 1.0f);
                glm::vec3 pole = glm::vec3(s == kLeft ? 1.0f : -1.0f, -0.9f, -0.2f);
                SolveTwoBone(*sk_, pose_, globals_, hm.upperArm[s], hm.lowerArm[s], hm.hand[s], target[s], pole, grip);
                if (grip > 0.97f) metrics_.carWheelError = std::max(metrics_.carWheelError, glm::distance(globals_[static_cast<size_t>(hm.hand[s])].pos, target[s]));
            }
        }
    }
    // Feet: a chair is higher off the floor than a car seat. Put the feet on the car's floor,
    // ahead of the seat (on the pedals, for the driver), instead of through it.
    // They go there as the body settles into the seat and leave as it gets up, not all at once.
    {
        bool down = carPhase_ == CarPhase::Seated || carPhase_ == CarPhase::ShutIn || carPhase_ == CarPhase::OpenOut;
        seatFeet_ += ((down ? 1.0f : 0.0f) - seatFeet_) * Damp(12.0f, dt);
    }
    // Getting in and out: the feet. One at a time, each lifted over the sill in an arc, the other
    // one where it stands (on the ground outside, or on the car's floor) meanwhile; and the trunk
    // ducked under the roof while the body goes through the door.
    const bool stepping = (carPhase_ == CarPhase::GetIn || carPhase_ == CarPhase::GetOut) && carSeat_ >= 0 && !carClipsOn_;
    stepIn_             = carPhase_ == CarPhase::GetIn ? Saturate(carT_ / kInTime) : carPhase_ == CarPhase::GetOut ? 1.0f - Saturate(carT_ / kOutTime) : seatFeet_;
    if (carClipsOn_ && (carPhase_ == CarPhase::GetIn || carPhase_ == CarPhase::GetOut)) stepIn_ = carSeatW_;
    // With the clips the feet are the clip's; those it stands on, on the ground.
    if (carClipsOn_) CarClipFeet(*car, dt);
    if (stepping) {
        const float     u    = stepIn_;  // 0 outside .. 1 seated
        const CarSeat&  seat = car->model->seats[static_cast<size_t>(carSeat_)];
        const glm::vec3 hip  = seat.hip;
        const float     floor = car->def.spec.groundClearance + 0.08f + sk_->AnkleHeight(kLeft);
        const bool      given = glm::dot(seat.feet, seat.feet) > 0.0f;
        // Under the roof: the trunk bends forward through the middle of it, the head stays up.
        {
            const float duck = 0.42f * std::sin(kPi * Ease(Saturate((u - 0.18f) / 0.66f)));
            auto        bend = [&](const std::vector<int>& chain, float angle) {
                const int n = static_cast<int>(chain.size());
                for (int i = 0; i < n; ++i) {
                    const int       b      = chain[static_cast<size_t>(i)];
                    const glm::quat global = globals_[static_cast<size_t>(b)].rot;
                    const glm::quat turn   = glm::angleAxis(angle / static_cast<float>(n), glm::vec3(1.0f, 0.0f, 0.0f));
                    pose_.local[static_cast<size_t>(b)].rot = glm::normalize(pose_.local[static_cast<size_t>(b)].rot * (glm::conjugate(global) * turn * global));
                    ComputeGlobals(*sk_, pose_, globals_);
                }
            };
            if (duck > 0.004f && !hm.spineChain.empty()) {
                bend(hm.spineChain, duck);
                if (!hm.neckChain.empty()) bend(hm.neckChain, -duck * 0.6f);
            }
        }
        // The leg nearer the car's middle goes in first and comes out last.
        const int first = stand.pos.x > hip.x ? kRight : kLeft;
        for (int f = 0; f < 2; ++f) {
            glm::vec3 spot{hip.x + (f == kLeft ? 0.13f : -0.13f), floor, hip.z + (driver ? 0.62f : 0.55f)};
            spot.y = std::min(spot.y, hip.y - 0.12f);
            if (given) spot = {seat.feet.x + (f == kLeft ? 0.13f : -0.13f), seat.feet.y, seat.feet.z};
            const float     s      = f == first ? Ease(Saturate((u - 0.04f) / 0.30f)) : Ease(Saturate((u - 0.66f) / 0.30f));
            const glm::vec3 at     = glm::mix(stepFeet_[f], spot, s) + kUp * (0.20f * std::sin(kPi * s));
            const glm::vec3 target = inv.Apply(car->vehicle.ToWorld(at));
            glm::quat       flat   = glm::conjugate(carRoot_.rot) * glm::angleAxis(Radians(-18.0f), glm::vec3(1.0f, 0.0f, 0.0f)) * sk_->operator[](hm.foot[f]).bindGlobal.rot;
            SolveTwoBone(*sk_, pose_, globals_, hm.thigh[f], hm.calf[f], hm.foot[f], target, glm::vec3(f == kLeft ? 0.25f : -0.25f, 1.0f, 0.4f), 1.0f, s > 0.97f ? &flat : nullptr);
        }
        seatFeet_ = u > 0.985f ? 1.0f : 0.0f;
    }
    if (!stepping && seatFeet_ > 0.005f && carSeat_ >= 0) {
        const CarSeat&  seat  = car->model->seats[static_cast<size_t>(carSeat_)];
        const glm::vec3 hip   = seat.hip;
        const float     floor = car->def.spec.groundClearance + 0.08f + sk_->AnkleHeight(kLeft);
        const bool      given = glm::dot(seat.feet, seat.feet) > 0.0f;
        for (int f = 0; f < 2; ++f) {
            glm::vec3 spot{hip.x + (f == kLeft ? 0.13f : -0.13f), floor, hip.z + (driver ? 0.62f : 0.55f)};
            // No further than the leg reaches, and never above the knee line of the seat.
            spot.y           = std::min(spot.y, hip.y - 0.12f);
            if (given) spot = {seat.feet.x + (f == kLeft ? 0.13f : -0.13f), seat.feet.y, seat.feet.z};
            glm::vec3 target = inv.Apply(car->vehicle.ToWorld(spot));
            // Flat on the car's floor, whichever way the seat leans the body.
            glm::quat flat   = glm::conjugate(carRoot_.rot) * glm::angleAxis(Radians(-18.0f), glm::vec3(1.0f, 0.0f, 0.0f)) * sk_->operator[](hm.foot[f]).bindGlobal.rot;
            SolveTwoBone(*sk_, pose_, globals_, hm.thigh[f], hm.calf[f], hm.foot[f], target, glm::vec3(f == kLeft ? 0.25f : -0.25f, 1.0f, 0.4f), seatFeet_, &flat);
        }
    }
    carShownPrev_ = carShownCount_ > 0 ? carShown_ : pose_;
    carShown_     = pose_;
    ++carShownCount_;
    metrics_.carSeatError = 0.0f;
    if (carPhase_ == CarPhase::Seated && carSeat_ >= 0) {
        metrics_.carSeatError = glm::distance(carWorld_.Apply(globals_[static_cast<size_t>(hm.hips)].pos), car->SeatHip(carSeat_));
    }
}

}  // namespace loco
