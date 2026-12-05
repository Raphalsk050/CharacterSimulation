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

}  // namespace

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
    Xform     stand = StandFrame(*car, carDoor_);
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
    carSeat_ = -1;
    for (int s = 0; s < car->SeatCount(); ++s) {
        const CarSeat& seat = car->model->seats[static_cast<size_t>(s)];
        if (seat.door != carDoor_) continue;
        if (seat.driver) {
            carSeat_ = s;
            break;
        }
        if (car->occupant[s] < 0 && carSeat_ < 0) carSeat_ = s;
    }
    // The hand nearer the handle does the work.
    glm::vec3 handle = World().Inverse().Apply(car->HandleWorld(carDoor_));
    carHand_         = handle.x > 0.0f ? kLeft : kRight;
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
    if (car->model->seats[static_cast<size_t>(seat)].driver) {
        car->vehicle.SetEngine(true);
        car->vehicle.SetParked(false);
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

    switch (carPhase_) {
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
        // The grip point sits a palm's length past the wrist.
        glm::vec3 wrist = target - SafeNormalize(target - globals_[static_cast<size_t>(hm.lowerArm[s])].pos, kFwd) * 0.08f;
        glm::vec3 pole  = CurrentPole(globals_, hm.upperArm[s], hm.lowerArm[s], hm.hand[s], glm::vec3(s == kLeft ? 1.0f : -1.0f, -0.4f, -0.5f));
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
                float lean = std::min(shortBy * 2.2f * wheelGrip_, 0.7f - leant);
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
    const bool stepping = (carPhase_ == CarPhase::GetIn || carPhase_ == CarPhase::GetOut) && carSeat_ >= 0;
    stepIn_             = carPhase_ == CarPhase::GetIn ? Saturate(carT_ / kInTime) : carPhase_ == CarPhase::GetOut ? 1.0f - Saturate(carT_ / kOutTime) : seatFeet_;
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
