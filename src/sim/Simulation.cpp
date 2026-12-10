#include "sim/Simulation.h"

#include "sim/MotionAudit.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <future>

#include "engine/animation/SkinnedModelLoader.h"
#include "engine/core/LoadProfile.h"
#include "world/Ballistics.h"
#include "world/Breakables.h"
#include "world/SceneFormat.h"

namespace loco {

namespace {
constexpr int kPropMask      = Layer::Static | Layer::Prop | Layer::Character | Layer::Ragdoll | Layer::Vehicle;
constexpr int kBulletMask    = Layer::Static | Layer::Prop | Layer::Ragdoll | Layer::Vehicle;

glm::vec3 ClosestOnSegment(const glm::vec3& p, const glm::vec3& a, const glm::vec3& b) {
    const glm::vec3 ab = b - a;
    const float     l2 = glm::dot(ab, ab);
    return l2 < 1e-12f ? a : a + ab * std::clamp(glm::dot(p - a, ab) / l2, 0.0f, 1.0f);
}

}  // namespace

Simulation::Simulation() = default;
Simulation::~Simulation() { Shutdown(); }

Breakables& Simulation::Breaks() {
    if (!breakables_) breakables_ = std::make_unique<Breakables>();
    return *breakables_;
}

bool Simulation::Init(const SimOptions& options, std::string* error) {
    Shutdown();
    options_ = options;
    // LOCO_ANIMSET=animsets/ual.json runs everything (game, tour, tests) on another animation set.
    if (const char* set = std::getenv("LOCO_ANIMSET"); set && *set) options_.animset = set;
    if (const char* v = std::getenv("LOCO_PENETRATION"); v && v[0] == '0') options_.bulletsGoThrough = false;
    std::string json = AssetPath(options_.animset), modelRel;
    float       height = 0.0f;
    const auto opening = std::chrono::steady_clock::now();
    auto       lastLap = opening;
    const auto lap     = [&](const char* what) {
        const auto now = std::chrono::steady_clock::now();
        se::LoadProfile::Add((std::string("sim: ") + what).c_str(), std::chrono::duration<double, std::milli>(now - lastLap).count());
        lastLap = now;
        std::printf("## start:   %-26s %6.2f s%c", what, std::chrono::duration<float>(now - opening).count(), 10);
        std::fflush(stdout);
    };
    if (!AnimSet::ReadCharacter(json, modelRel, height, error)) return false;
    modelPath_   = AssetPath(modelRel);
    modelHeight_ = height;
    characterModels_.clear();
    auto data  = se::SkinnedModelLoader::Load(modelPath_);
    if (!data) {
        if (error) *error = "could not load character model " + modelPath_;
        return false;
    }
    model_ = std::shared_ptr<se::SkinnedModelData>(std::move(data));
    if (!skeleton_.Build(*model_, height)) {
        if (error) *error = "character model is not a humanoid: " + modelPath_;
        return false;
    }
    lap("character model");
    // The animations on a thread of their own while the level is laid out: neither reads anything
    // of the other, and the level is then ready seconds sooner (SimOptions::levelReady: what is
    // drawn of it can be made meanwhile).
    std::string animError;
    auto        animations = std::async(std::launch::async, [&] {
        se::LoadProfile::Scope timed("sim: animations (own thread)");
        return anims_.Load(json, skeleton_, &animError);
    });
    // LOCO_LOAD_SERIAL=1: the animations first, then the level, as it was (what the overlap saves).
    if (const char* serial = std::getenv("LOCO_LOAD_SERIAL"); serial && serial[0] == '1') animations.wait();
    // LOCO_SCENE=<path> overrides the level with a Blender-exported scene.json.
    if (options_.level.empty()) {
        if (const char* sc = std::getenv("LOCO_SCENE"); sc && *sc) options_.level = std::string("scene:") + sc;
    }
    if (IsSceneLevelSpec(options_.level)) {
        std::string sceneError;
        if (!LoadSceneFromFile(options_.level, level_, &sceneError)) {
            animations.wait();
            if (error) *error = sceneError;
            return false;
        }
    } else {
        level_ = options_.level == "city" ? BuildCityLevel() : options_.level == "islands" ? BuildIslandsLevel() : options_.level == "police" ? BuildPoliceLevel() : options_.level == "water" ? BuildWaterLevel() : options_.level == "forest" ? BuildForestLevel() : options_.level == "range" ? BuildRangeLevel() : options_.level == "gi" ? BuildGiLabLevel() : options_.level == "clusters" ? BuildClusterLabLevel() : options_.level == "crowd" ? BuildCrowdLevel() : options_.vehicleLevel ? BuildVehicleTestLevel() : options_.flatLevel ? BuildFlatLevel() : BuildAnimationTestLevel();
    }
    lap("level laid out");
    if (options_.levelReady) options_.levelReady();
    const bool animated = animations.get();
    lap("animations (waited for)");
    if (!animated) {
        if (error) *error = animError;
        return false;
    }
    int clips = 0;
    for (const AnimSlot& s : anims_.Slots()) clips += s.clip != nullptr;
    std::printf("## start:   animations: %d clips %s, digest %016llx%c", clips, anims_.FromCache() ? "read from the cache" : "imported",
                static_cast<unsigned long long>(anims_.Digest()), 10);
    Reset();
    lap("physics, people, cars");
    // Which edges can be climbed, judged as a character judges them, and a band on each to show it.
    climbEdges_ = SurveyClimbEdges(level_, *physics_);
    for (const ClimbEdge& e : climbEdges_) {
        const LevelZone* zone = level_.ZoneAt(0.5f * (e.a + e.b));
        if (!zone || zone->bands) level_.boxes.push_back(ClimbEdgeMark(e));  // the interiors have none: real places
    }
    lap("climbable edges");
    return true;
}

namespace {
// Two skeletons the same bone for bone: names, parents, rest pose, and the same scale and turn from
// the file to the character (what the drawn mesh is posed through: RenderWorld's ToEnginePose).
bool SameRig(const Skeleton& a, const Skeleton& b) {
    if (a.Count() != b.Count() || std::abs(a.BindScale() - b.BindScale()) > 1e-5f * std::abs(a.BindScale())) return false;
    for (int c = 0; c < 4; ++c)
        for (int r = 0; r < 4; ++r)
            if (std::abs(a.GlobalInverse()[c][r] - b.GlobalInverse()[c][r]) > 1e-4f) return false;
    for (int i = 0; i < a.Count(); ++i) {
        const Bone& x = a[i];
        const Bone& y = b[i];
        if (x.name != y.name || x.parent != y.parent) return false;
        if (glm::distance(x.bindLocal.pos, y.bindLocal.pos) > 1e-4f || std::abs(glm::dot(x.bindLocal.rot, y.bindLocal.rot)) < 1.0f - 1e-6f) return false;
    }
    return true;
}
}  // namespace

const std::vector<std::string>& Simulation::CharacterModels() {
    if (!characterModels_.empty() || modelPath_.empty()) return characterModels_;
    namespace fs = std::filesystem;
    characterModels_.push_back(modelPath_);
    std::vector<std::string> found;
    std::error_code          ec;
    const fs::path           packs = AssetPath("packs");
    for (auto it = fs::recursive_directory_iterator(packs, ec); !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
        if (it.depth() > 0) it.disable_recursion_pending();  // (packs/<pack>/<file>.glb)
        if (!it->is_regular_file(ec)) continue;
        std::string ext = it->path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        if (ext != ".glb" || fs::equivalent(it->path(), modelPath_, ec)) continue;
        const auto data = se::SkinnedModelLoader::Load(it->path().string());
        Skeleton   other;
        if (data && other.Build(*data, modelHeight_) && SameRig(skeleton_, other)) found.push_back(it->path().string());
    }
    std::sort(found.begin(), found.end());
    characterModels_.insert(characterModels_.end(), found.begin(), found.end());
    return characterModels_;
}

void Simulation::Shutdown() {
    for (auto& c : characters_) c->Shutdown();
    characters_.clear();
    brains_.clear();
    police_.reset();
    props_.clear();
    firedProps_.clear();
    debris_.clear();
    if (breakables_) breakables_->Clear();
    grenades_.clear(), blasts_.clear();
    for (auto& c : cars_) c->Shutdown();
    cars_.clear();
    ripples_.reset();
    spray_.reset();
    water_.reset();
    physics_.reset();
    model_.reset();
}

void Simulation::Reset() {
    for (auto& c : characters_) c->Shutdown();
    characters_.clear();
    brains_.clear();
    police_.reset();
    props_.clear();
    firedProps_.clear();
    propPrevVel_.clear();
    propHitCooldown_.clear();
    debris_.clear();  // their bodies go with the old physics world
    grenades_.clear(), blasts_.clear();
    keptRounds_.clear();
    events_.clear();
    time_        = 0.0;
    reinforceIn_ = 0.0f;
    playerAimed_ = false;
    reinforced_ = reusedBodies_ = 0, lastReinforcement_ = -1;
    portalTrips_ = 0;
    levelAsked_.clear();
    lastPortal_.clear();
    for (auto& c : cars_) c->Shutdown();
    cars_.clear();
    carCrashSeen_.clear();

    // A new physics world: the old one keeps its contact caches and solving order, and the same
    // test gave another result after other tests than on its own.
    ripples_.reset();
    spray_.reset();
    water_.reset();
    physics_.reset();
    physics_ = std::make_unique<PhysicsWorld>();
    feetWas_.clear(), dryFall_.clear(), carDrowned_.clear(), splashedAt_.clear();
    physics_->SetPreTick([this](float dt) {
        for (auto& c : cars_) c->PreTick(dt);
    });
    for (auto& box : level_.boxes) {
        if (!box.collide) continue;
        ShapeDesc s;
        s.type   = ShapeDesc::Box;
        s.half   = box.half;
        box.body = physics_->AddBody(s, {box.center, box.rot}, 0.0f, box.walkway ? Layer::Walkway : Layer::Static, Layer::All, {BodyKind::World, -1, -1, !box.climbable},
                                     box.friction, 0.05f);
    }
    // Data-driven scene instances (TriangleMesh / Compound / primitive colliders).
    if (level_.scene) {
        for (size_t i = 0; i < level_.scene->instances.size(); ++i) {
            level_.scene->instances[i].body = -1;
            BuildSceneInstanceBody(i);
        }
    }
    // Panes, boards and panels that break where they are struck: each one piece, whole again.
    Breaks().Build(level_.panels, *physics_);
    // Ground from height maps (the water lab's basin): all of it, it is small.
    for (const LevelHeightfield& f : level_.fields) {
        ShapeDesc s;
        s.type    = ShapeDesc::Heightfield;
        s.heights = f.heights;
        s.columns = f.columns, s.rows = f.rows, s.spacing = f.spacing;
        physics_->AddBody(s, {glm::vec3(f.corner.x, 0.0f, f.corner.y), kQuatIdentity}, 0.0f, Layer::Static, Layer::All, {BodyKind::World, -1, -1, true}, 0.85f, 0.05f);
    }
    // Water: whatever is in it is held up and slowed at every substep.
    if (!level_.water.empty()) {
        water_ = std::make_unique<Water>(*physics_);
        for (const WaterVolume& w : level_.water) water_->Add(w);
        physics_->SetWater(water_.get());
        ripples_ = std::make_unique<WaterRipples>();
        spray_   = std::make_unique<WaterSpray>();
        rippleBones_.clear();
    }
    // The ground of a height map: under where one starts and where the cars stand.
    ground_.Clear();
    if (level_.islands) {
        std::vector<glm::vec3> at{level_.playerSpawn};
        for (const auto& cs : level_.cars) at.push_back(cs.pos);
        ground_.Keep(*physics_, *level_.islands, at);
    }

    BuildFixtures();
    journal_.clear();
    fixtureCandidate_ = touching_ = -1;
    mission_ = ApartmentMorning();

    if (options_.spawnProps) {
        for (const auto& s : level_.props) AddProp(s.def, s.pose);
    }
    auto player = std::make_unique<Character>();
    player->Init(0, this, &skeleton_, &anims_, level_.playerSpawn, level_.playerYaw);
    player->tuning.bulletShock = options_.playerBulletShock;
    characters_.push_back(std::move(player));
    if (options_.spawnNpcs) {
        for (const auto& n : level_.npcs) SpawnNpc(n);
    }
    if (options_.spawnCars) {
        for (const auto& cs : level_.cars) {
            CarDef def = CarLibrary::Hatchback();
            for (const auto& d : CarLibrary::All()) {
                if (d.model == cs.car) def = d;
            }
            if (cs.paint.x >= 0.0f) def.paint = cs.paint;
            int car = AddCar(def, {cs.pos, YawQuat(cs.yaw)});
            if (car >= 0 && cs.driver && options_.spawnNpcs) {
                NpcSpawn who;
                who.pos = cs.pos + glm::vec3(0.0f, 0.0f, 3.0f);
                who.yaw = cs.yaw;
                int id  = SpawnNpc(who);
                characters_[static_cast<size_t>(id)]->EnterCarNow(car, 0);
                cars_[static_cast<size_t>(car)]->vehicle.SetEngine(false);
                cars_[static_cast<size_t>(car)]->vehicle.SetParked(true);
            }
        }
    }
    camera_.Reset(level_.playerSpawn, level_.playerYaw);
}

int Simulation::BuildSceneInstanceBody(size_t index) {
    if (!physics_ || !level_.scene || index >= level_.scene->instances.size()) return -1;
    SceneInstance& inst = level_.scene->instances[index];
    if (inst.body >= 0) {
        physics_->RemoveBody(inst.body);
        inst.body = -1;
    }
    if (!inst.collide || !inst.visible) return -1;
    ShapeDesc shape;
    if (!level_.scene->BuildColliderShape(inst, shape)) return -1;
    const SceneArchetype* arch     = level_.scene->FindArchetype(inst.archetype);
    const bool            climb    = inst.climbable && (!arch || arch->climbable);
    inst.body                      = physics_->AddBody(shape, {inst.pos, inst.rot}, 0.0f, Layer::Static, Layer::All,
                                                       {BodyKind::World, -1, static_cast<int>(index), !climb}, 0.9f, 0.05f);
    return inst.body;
}

void Simulation::RemoveSceneInstanceBody(size_t index) {
    if (!physics_ || !level_.scene || index >= level_.scene->instances.size()) return;
    SceneInstance& inst = level_.scene->instances[index];
    if (inst.body >= 0) {
        physics_->RemoveBody(inst.body);
        inst.body = -1;
    }
}

bool Simulation::UpdateSceneInstanceTransform(const std::string& guid, const glm::vec3& pos, const glm::quat& rot, const glm::vec3& scale) {
    if (!level_.scene) return false;
    const int idx = level_.scene->FindInstanceIndex(guid);
    if (idx < 0) return false;
    SceneInstance& inst        = level_.scene->instances[static_cast<size_t>(idx)];
    const bool     scaleChanged = glm::length(inst.scale - scale) > 1e-4f;
    inst.pos                    = pos;
    inst.rot                    = glm::length(rot) > 1e-6f ? glm::normalize(rot) : kQuatIdentity;
    inst.scale                  = glm::max(glm::abs(scale), glm::vec3(1e-4f));
    ++level_.scene->revision;
    if (physics_ && inst.body >= 0) {
        physics_->SetPose(inst.body, {inst.pos, inst.rot});
        if (scaleChanged) {
            // Rebuilding non-uniform primitive colliders or scaling BVH/Compound shapes cleanly.
            const ShapeDesc& cur = physics_->Shape(inst.body);
            if (cur.type == ShapeDesc::TriangleMesh || cur.type == ShapeDesc::Compound) {
                physics_->SetScale(inst.body, inst.scale);
            } else {
                BuildSceneInstanceBody(static_cast<size_t>(idx));
            }
        }
    }
    return true;
}

bool Simulation::ReloadSceneFromDisk(std::string* error) {
    if (!level_.scene || level_.scene->sourcePath.empty()) {
        if (error) *error = "current level is not backed by a scene file";
        return false;
    }
    Level reloaded;
    if (!LoadSceneFromFile(level_.scene->sourcePath, reloaded, error)) return false;
    level_ = std::move(reloaded);
    Reset();
    climbEdges_ = SurveyClimbEdges(level_, *physics_);
    for (const ClimbEdge& e : climbEdges_) {
        const LevelZone* zone = level_.ZoneAt(0.5f * (e.a + e.b));
        if (!zone || zone->bands) level_.boxes.push_back(ClimbEdgeMark(e));
    }
    return true;
}

int Simulation::AddCar(const CarDef& def, const Xform& origin) {
    auto model = LoadVehicleModel(def.model);
    if (!model) return -1;
    auto car   = std::make_unique<Car>();
    int  index = static_cast<int>(cars_.size());
    if (!car->Init(*physics_, def, model, {origin.pos + kUp * 0.02f, origin.rot}, index)) return -1;
    if (water_) {
        // A car in water floats on the air in its cabin and boot and goes down as water comes in
        // through the gaps of its doors and floor; its engine bay and wheel arches are open, full
        // as soon as they are under, so it floats nose down and sinks nose first. Of its shape,
        // 0.92 is room for water (metal, glass and the engine are the rest).
        const VehicleSpec& s = car->vehicle.Spec();
        WaterBodyParams    w;
        w.hollow  = 0.92f;  // the cabin
        w.gapArea = 0.04f;
        WaterRoom bay;      // the engine bay: open below, the engine and its parts fill most of it
        bay.min   = glm::vec3(-0.5f * s.size.x - 0.1f, -1.0f, 0.5f * s.size.z * 0.42f) - s.com;
        bay.max   = glm::vec3(0.5f * s.size.x + 0.1f, s.size.y * 0.58f, 0.5f * s.size.z + 0.2f) - s.com;
        bay.share = 0.3f, bay.open = true;
        WaterRoom boot;     // the boot: closed better than the doors, it keeps its air long after the cabin
        boot.min   = glm::vec3(-0.5f * s.size.x - 0.1f, -1.0f, -0.5f * s.size.z - 0.2f) - s.com;
        boot.max   = glm::vec3(0.5f * s.size.x + 0.1f, s.size.y + 0.5f, -0.5f * s.size.z * 0.56f) - s.com;
        boot.share = 0.85f, boot.gapArea = 0.004f;
        w.rooms    = {bay, boot};
        water_->SetBody(car->vehicle.Body(), w);
    }
    cars_.push_back(std::move(car));
    carCrashSeen_.push_back(0);
    return index;
}

Car* Simulation::PutPlayerInCar(const std::string& name, const glm::vec3& pos, float yaw) {
    KeepGround({pos});
    Car* car = nullptr;
    for (auto& c : cars_) {
        if (c->def.model == name && c->occupant[0] < 0) {
            car = c.get();
            break;
        }
    }
    if (!car) {
        for (const auto& d : CarLibrary::All()) {
            if (d.model == name) {
                int i = AddCar(d, {pos, YawQuat(yaw)});
                car   = GetCar(i);
            }
        }
    }
    if (!car) return nullptr;
    if (Player().InVehicle()) Player().Teleport(pos, yaw);
    car->Reset({pos + kUp * 0.02f, YawQuat(yaw)});
    Player().EnterCarNow(car->index, 0);
    camera_.Reset(pos, yaw);
    return car;
}

int Simulation::AddProp(const PropDef& def, const Xform& pose) {
    Prop p;
    p.def   = def;
    p.spawn = pose;
    p.ammo    = def.weapon.magazine;
    p.reserve = def.weapon.reserve;
    p.sips    = def.sips;
    int index = static_cast<int>(props_.size());
    p.body    = physics_->AddBody(def.shape, pose, def.mass, Layer::Prop, kPropMask, {BodyKind::Prop, index, -1}, def.friction, def.restitution);
    // In water: a gun is steel and polymer, 2.6 t/m^3 on the whole, though its box is mostly air.
    if (water_ && def.weapon.kind != WeaponKind::None) {
        WaterBodyParams w;
        w.displaced = def.mass / 2600.0f;
        water_->SetBody(p.body, w);
    }
    if (def.soft) {
        // A soft bag: its lattice and strap (laid out for a wearer when it is put on).
        SoftBagDesc d;
        d.half = def.shape.half;
        p.soft = std::make_shared<SoftBag>();
        p.soft->Setup(d);
        p.soft->Lay(pose);
    }
    props_.push_back(p);
    propPrevVel_.push_back(glm::vec3(0.0f));
    propHitCooldown_.push_back(0.0f);
    return index;
}

int Simulation::Launch(const PropDef& def, const glm::vec3& from, const glm::vec3& target, float speed) {
    glm::vec3 d    = target - from;
    float     dist = glm::length(d);
    glm::vec3 dir  = dist > 1e-4f ? d / dist : kFwd;
    // Long axis along the flight.
    int       idx  = AddProp(def, {from, FromTo(kFwd, dir)});
    float     T    = dist / std::max(speed, 0.1f);
    physics_->SetVelocity(props_[static_cast<size_t>(idx)].body, dir * speed + kUp * (0.5f * 9.81f * T), glm::vec3(0.0f));
    return idx;
}

int Simulation::SpawnNpc(const NpcSpawn& spawn) { return MakeNpc(static_cast<int>(characters_.size()), spawn); }

bool Simulation::ReviveNpc(int id) {
    if (id <= 0 || id >= static_cast<int>(characters_.size())) return false;
    const Character& c  = *characters_[static_cast<size_t>(id)];
    const NpcBrain&  b  = brains_[static_cast<size_t>(id - 1)];
    const Ragdoll&   rd = c.GetRagdoll();
    glm::vec3        at = rd.Built() && rd.Simulated() ? rd.PartPose(Ragdoll::Pelvis).pos : c.Position();
    // (On the floor under where the hips are.)
    RayHit hit;
    if (physics_->Raycast(at + kUp * 1.0f, at - kUp * 3.0f, hit, Layer::Static)) at = hit.point;
    else at.y = c.Position().y;
    NpcSpawn s;
    s.pos       = at;
    s.yaw       = c.Yaw();
    s.behaviour = b.behaviour;
    s.waypoints = b.waypoints;
    s.tint      = b.tint;
    s.immortal  = c.tuning.immortal;
    MakeNpc(id, s);
    return true;
}

void Simulation::SetNpcsReact(bool on) {
    options_.npcsReact = on;
    if (on) return;
    // Calm at once: no running off, no crouching where it stopped.
    for (NpcBrain& b : brains_) b.fleeFor = b.dodgeFor = b.aimedFor = 0.0f, b.fleeing = false, b.how = Mood{};
}

int Simulation::MakeNpc(int id, const NpcSpawn& spawn) {
    auto npc = std::make_unique<Character>();
    npc->tuning.immortal  = spawn.immortal;
    npc->tuning.lobAssist = true;  // (a brain aims at a spot, not along a line)
    // (The turning clips are the player's: a clip's turn takes its own path round a corner, and the
    // brains steer along theirs.)
    npc->tuning.turnClips = false;
    // (Motion matching is the player's too, as it was before it became the default: matched, a body
    // turning about is held back while it turns, and what the squad does in a given time, tuned on
    // the blend, comes out otherwise: one fled 1.6 m where 2.5 m is asked. LOCO_MM=1: everyone.)
    if (!std::getenv("LOCO_MM")) npc->tuning.motionMatching = false;
    // (Officers and bystanders fire aimed: from the hip is the player's, fire without the aim button.)
    npc->tuning.hipFire = false;
    // Bystanders do not all stand the same way; an officer is on its feet and alert (no idle
    // fidget). (Said before it is made: made once, not again for each.)
    const char* idles[] = {"fold_arms", "phone", "idle", "talk"};
    npc->SetIdleSlot(spawn.behaviour == NpcBehaviour::Police ? "idle" : spawn.behaviour == NpcBehaviour::Talk ? "talk" : idles[id % 4]);
    npc->Init(id, this, &skeleton_, &anims_, spawn.pos, spawn.yaw, characters_.empty() ? nullptr : characters_[0].get());
    npc->tuning.bulletShock = options_.npcBulletShock;
    const bool anew = id < static_cast<int>(characters_.size());
    if (anew) {
        // (Whoever was in this place before: its body and its mover leave the physics world, and
        // the rounds it had put away go with it.)
        characters_[static_cast<size_t>(id)]->Shutdown();
        characters_[static_cast<size_t>(id)] = std::move(npc);
        keptRounds_.erase(std::remove_if(keptRounds_.begin(), keptRounds_.end(), [&](const KeptRounds& k) { return k.character == id; }), keptRounds_.end());
    } else {
        characters_.push_back(std::move(npc));
    }
    NpcBrain b;
    b.behaviour = spawn.behaviour;
    b.waypoints = spawn.waypoints;
    b.home      = spawn.pos;
    b.homeYaw   = spawn.yaw;
    b.tint      = spawn.tint;
    {
        auto part = [&](uint32_t salt) {
            uint32_t h = static_cast<uint32_t>(id + 1) * 2654435761u + salt * 40503u;
            h ^= h >> 15, h *= 2246822519u, h ^= h >> 13;
            return static_cast<float>(h & 0xffffu) / 65535.0f;
        };
        b.who = Persona::From(part(1), part(2), part(3), part(4));
    }
    if (anew) brains_[static_cast<size_t>(id - 1)] = b;
    else brains_.push_back(b);
    Character& made = *characters_[static_cast<size_t>(id)];
    if (spawn.behaviour == NpcBehaviour::Police) {
        // An officer: armed, one of the squad.
        // Backing away from someone, it cannot sprint off backwards: it turns first.
        made.tuning.backPush = 2.5f;
        if (spawn.weapon != WeaponModel::None) GiveWeapon(made, spawn.weapon, true);
        if (!police_) police_ = std::make_unique<PoliceSquad>(*this);
        if (police_->Has(id)) police_->Renew(id, spawn.weapon);
        else police_->Add(id, spawn.weapon);
    }
    return id;
}

namespace {
constexpr float kReinforceFirst = 6.0f;  // s after an officer falls before the first one comes in
}

// The police yard is never empty for long (SimOptions::policeKeep): with fewer officers on their
// feet than that, one more comes in a few seconds after one falls, and every few seconds after
// that while they are short. Each comes in by a way in the player cannot see from where they are
// (markers police_in*), not too near them: the one nearest to the fight's own range of them. It
// knows what the squad knows (it was called in). It comes in the body of a fallen officer that
// has lain a while out of the player's sight, made somebody new (its own nerve and hand, its own
// weapon): the yard does not fill up with bodies, nor the frame with their cost. A new body only
// when no such one is there, and never more bodies than twice the number kept.
void Simulation::Reinforce(float dt) {
    if (options_.policeKeep <= 0 || !police_) return;
    int alive = 0;
    for (const Cop& cop : police_->Cops()) {
        const Character* c = GetCharacter(cop.character);
        alive += c && c->Alive() ? 1 : 0;
    }
    if (alive >= options_.policeKeep) {
        reinforceIn_ = kReinforceFirst;
        return;
    }
    if ((reinforceIn_ -= dt) > 0.0f) return;
    reinforceIn_         = 1.0f;  // (nowhere to come in, or no body to come in: looked at again in a second)
    Character&      player = Player();
    const glm::vec3 eye    = player.HeadWorld();
    // (Cars hide what is behind them, but not the one the player sits in: the ray starts in it.)
    const int       walls  = player.InVehicle() ? Layer::Static : Layer::Static | Layer::Vehicle;
    auto            unseen = [&](const glm::vec3& at) {
        RayHit hit;
        return physics_->Raycast(eye, at, hit, walls);
    };
    // The way in.
    const Level::Marker* way  = nullptr;
    float                best = 1e9f;
    for (const Level::Marker& m : level_.markers) {
        if (m.name.rfind("police_in", 0) != 0) continue;
        const float d = glm::length(Flatten(m.pos - player.Position()));
        if (d < 25.0f || !unseen(m.pos + kUp * 1.6f) || !unseen(m.pos + kUp * 0.4f)) continue;
        bool taken = false;  // somebody standing on it (the one who came in before has not moved off yet)
        for (const auto& c : characters_) taken = taken || (c->Alive() && glm::length(Flatten(c->Position() - m.pos)) < 1.5f);
        if (taken) continue;
        const float cost = std::abs(d - 35.0f);
        if (cost < best) best = cost, way = &m;
    }
    if (!way) return;
    // The body: the one that has lain longest out of the player's sight (eight seconds at least,
    // unless the squad already has all the bodies it may have).
    int        body    = -1;
    float      longest = 0.0f;
    const bool full    = static_cast<int>(police_->Cops().size()) >= 2 * options_.policeKeep;
    for (const Cop& cop : police_->Cops()) {
        Character* c = GetCharacter(cop.character);
        if (!c || c->State() != BodyState::Dead || cop.state != Cop::State::Down || (cop.stateTime < 8.0f && !full)) continue;
        if (!unseen(c->GetRagdoll().BoneWorld(Ragdoll::Pelvis).pos + kUp * 0.2f)) continue;
        if (cop.stateTime > longest) longest = cop.stateTime, body = cop.character;
    }
    if (body < 0 && full) return;
    const WeaponModel arms[6] = {WeaponModel::Pistol, WeaponModel::Rifle, WeaponModel::Smg, WeaponModel::Pistol, WeaponModel::Shotgun, WeaponModel::Rifle};
    NpcSpawn          spawn;
    spawn.pos       = way->pos;
    spawn.yaw       = YawOf(Flatten(player.Position() - way->pos));
    spawn.behaviour = NpcBehaviour::Police;
    spawn.weapon    = arms[reinforced_ % 6];
    spawn.tint      = {0.07f, 0.11f, 0.30f};
    lastReinforcement_ = MakeNpc(body >= 0 ? body : static_cast<int>(characters_.size()), spawn);
    ++reinforced_;
    reusedBodies_ += body >= 0 ? 1 : 0;
    // The next in three and a half to five and a half seconds, if they are still short.
    uint32_t h = static_cast<uint32_t>(reinforced_) * 2654435761u;
    h ^= h >> 15, h *= 2246822519u, h ^= h >> 13;
    reinforceIn_ = 3.5f + 2.0f * static_cast<float>(h & 0xffffu) / 65535.0f;
}

int Simulation::AddPolice(const glm::vec3& pos, float yaw, WeaponModel weapon) {
    NpcSpawn spawn;
    spawn.pos       = pos;
    spawn.yaw       = yaw;
    spawn.behaviour = NpcBehaviour::Police;
    spawn.weapon    = weapon;
    spawn.tint      = {0.07f, 0.11f, 0.30f};
    return SpawnNpc(spawn);
}

// The pads to the two places and back: standing on one on foot (not in the air, not down, not
// at a wheel or in the middle of a climb) takes the player to its marker. The marker is off every
// pad, so arriving does not send the player straight back.
void Simulation::UsePortals() {
    Character& p = Player();
    if (p.State() != BodyState::Locomotion || p.InVehicle() || !p.Mover().Grounded()) return;
    for (const LevelPortal& portal : level_.portals) {
        const glm::vec3 d = p.Position() - portal.pos;
        if (glm::length(Flatten(d)) > portal.radius || std::abs(d.y) > 0.4f) continue;
        if (portal.to.rfind("level:", 0) == 0) {
            if (levelAsked_.empty()) levelAsked_ = portal.to, lastPortal_ = portal.name, Log("pad", portal.name);
            return;
        }
        if (TeleportPlayerTo(portal.to)) {
            ++portalTrips_;
            lastPortal_ = portal.name;
            Log("pad", portal.name);
        }
        return;
    }
}

void Simulation::KeepGround(const std::vector<glm::vec3>& extra) {
    if (!level_.islands || !physics_) return;
    std::vector<glm::vec3> at = extra;
    for (const auto& c : characters_) at.push_back(c->Position());
    for (const auto& c : cars_) at.push_back(c->vehicle.Origin().pos);
    ground_.Keep(*physics_, *level_.islands, at);
}

void Simulation::TeleportPlayer(const glm::vec3& feet, float yaw) {
    KeepGround({feet});
    Player().Teleport(feet, yaw);
    camera_.Reset(feet, yaw);
}

bool Simulation::TeleportPlayerTo(const std::string& marker) {
    const auto* m = level_.FindMarker(marker);
    if (!m) return false;
    TeleportPlayer(m->pos, m->yaw);
    return true;
}

int Simulation::GiveWeapon(Character& c, WeaponModel model, bool equip) {
    if (model == WeaponModel::None) return -1;
    const PropDef def  = PropLibrary::Weapon(model);
    const int     have = c.WeaponProp(def.weapon.kind);
    if (have >= 0) {
        // The one of this kind it carries becomes the new one: same prop, new body and numbers.
        Prop&       p    = props_[static_cast<size_t>(have)];
        const Xform pose = physics_->GetPose(p.body);
        physics_->RemoveBody(p.body);
        p.def     = def;
        p.body    = physics_->AddBody(def.shape, pose, def.mass, Layer::Held, 0, {BodyKind::Prop, have, -1}, def.friction, def.restitution);
        physics_->SetKinematic(p.body, true);
        p.ammo    = def.weapon.magazine;
        p.reserve = def.weapon.reserve;
        p.anim    = WeaponAnim{};
        c.WeaponChanged(have);
        if (equip) c.EquipWeapon(def.weapon.kind);
        return have;
    }
    const int idx = AddProp(def, {c.Position() + kUp * 1.0f, YawQuat(c.Yaw())});
    c.TakeWeapon(idx, equip);
    return idx;
}

bool Simulation::SelectWeapon(Character& c, WeaponModel model) {
    const BodyState s = c.State();
    if ((s != BodyState::Locomotion && s != BodyState::Land) || c.InVehicle() || c.TwoHandItem() >= 0) return false;
    if (model == WeaponModel::None) {
        c.EquipWeapon(WeaponKind::None);
        return true;
    }
    const WeaponKind kind = PropLibrary::Weapon(model).weapon.kind;
    const int        have = c.WeaponProp(kind);
    if (have >= 0 && props_[static_cast<size_t>(have)].def.weapon.model == model) {
        c.EquipWeapon(kind);
        return true;
    }
    auto kept = [&](WeaponModel m) {
        return std::find_if(keptRounds_.begin(), keptRounds_.end(), [&](const KeptRounds& k) { return k.character == c.Id() && k.model == m; });
    };
    if (have >= 0) {
        // The one it carries of this kind is put away with what is left in it.
        const Prop& old = props_[static_cast<size_t>(have)];
        auto        it  = kept(old.def.weapon.model);
        if (it == keptRounds_.end()) it = keptRounds_.insert(keptRounds_.end(), KeptRounds{c.Id(), old.def.weapon.model});
        it->ammo    = old.ammo;
        it->reserve = old.reserve;
    }
    const int idx = GiveWeapon(c, model, true);
    if (auto it = kept(model); idx >= 0 && it != keptRounds_.end()) {
        props_[static_cast<size_t>(idx)].ammo    = it->ammo;
        props_[static_cast<size_t>(idx)].reserve = it->reserve;
    }
    return idx >= 0;
}

int Simulation::RoundsOf(const Character& c, WeaponModel model, int* reserve) const {
    if (model == WeaponModel::None) return -1;
    const int have = c.WeaponProp(PropLibrary::Weapon(model).weapon.kind);
    if (have >= 0 && props_[static_cast<size_t>(have)].def.weapon.model == model) {
        if (reserve) *reserve = props_[static_cast<size_t>(have)].reserve;
        return props_[static_cast<size_t>(have)].ammo;
    }
    for (const KeptRounds& k : keptRounds_) {
        if (k.character != c.Id() || k.model != model) continue;
        if (reserve) *reserve = k.reserve;
        return k.ammo;
    }
    return -1;
}

void Simulation::Drop(const WeaponDrop& drop) {
    if (drop.model == WeaponModel::None) return;
    const WeaponLook& look = Weapons::Look(drop.model);
    Debris            d;
    d.serial  = ++debrisSerial_;
    d.model   = drop.model;
    d.casing  = drop.casing;
    float mass = 0.01f;
    Xform pose;
    if (drop.casing) {
        const bool pistol = PropLibrary::Weapon(drop.model).weapon.kind == WeaponKind::Pistol;
        d.half = look.shell ? glm::vec3(0.0105f, 0.0105f, 0.030f) : pistol ? glm::vec3(0.0046f, 0.0046f, 0.0095f) : glm::vec3(0.0048f, 0.0048f, 0.0225f);
        mass   = look.shell ? 0.035f : pistol ? 0.006f : 0.012f;
        pose   = {drop.weapon.Apply(look.ejectPort), drop.weapon.rot};
        d.life = 6.0f;
    } else {
        const Xform frame{look.magCentre, glm::angleAxis(glm::radians(look.magTilt), glm::vec3(1, 0, 0))};
        d.half       = look.magHalf;
        d.meshInBody = frame.Inverse();
        mass         = PropLibrary::Weapon(drop.model).weapon.kind == WeaponKind::Pistol ? 0.12f : 0.25f;
        pose         = drop.weapon * frame;
        d.life       = 40.0f;
    }
    ShapeDesc s;
    s.type = ShapeDesc::Box;
    s.half = d.half;
    d.body = physics_->AddBody(s, pose, mass, Layer::Debris, Layer::Static, {BodyKind::Debris, -1, -1}, 0.6f, drop.casing ? 0.35f : 0.15f);
    physics_->SetVelocity(d.body, drop.velocity, drop.spin);
    // Only so many lie about: the oldest of the kind goes.
    const size_t most = drop.casing ? 30 : 10;
    size_t       have = 0;
    for (const auto& o : debris_) have += o.casing == d.casing ? 1 : 0;
    for (size_t i = 0; i < debris_.size() && have >= most; ++i) {
        if (debris_[i].casing != d.casing) continue;
        physics_->RemoveBody(debris_[i].body);
        debris_.erase(debris_.begin() + static_cast<long>(i));
        --have;
        break;
    }
    debris_.push_back(d);
}

void Simulation::UpdateDebris(float dt) {
    for (size_t i = 0; i < debris_.size();) {
        debris_[i].age += dt;
        if (debris_[i].age > debris_[i].life) {
            physics_->RemoveBody(debris_[i].body);
            debris_.erase(debris_.begin() + static_cast<long>(i));
        } else {
            ++i;
        }
    }
}

// ------------------------------------------------------------------------------------------
void Simulation::Fire(const BulletShot& shot) {
    if (police_ && shot.shooter == 0) police_->ShotFired(shot.from, shot.dir);  // the squad hears the player fire, and ducks
    // ... and the people in the street hear it too.
    if (options_.npcsReact && shot.shooter == 0) {
        for (size_t i = 0; i < brains_.size(); ++i) {
            const Character& n = *characters_[i + 1];
            if (brains_[i].behaviour == NpcBehaviour::Police || !n.Alive()) continue;
            const float d = glm::distance(n.Position(), shot.from);
            if (d < 30.0f) Feel(brains_[i].who, brains_[i].how, Stimulus::NearMiss, 1.6f * (1.0f - d / 40.0f));
        }
    }
    // The round's way (world/Ballistics.h): leg after leg, through what it can go through (glass,
    // boards, sheet metal, a car's sides), losing energy and turned a little at each, until
    // something stops it, it runs out of energy or out of range.
    const float muzzle  = MuzzleEnergy(shot.weapon);
    float       energy  = muzzle;
    glm::vec3   start   = shot.from, dir = shot.dir;
    float       range   = shot.weapon.range;
    int         ignore  = -1;  // a car the round is inside of: its own shell is not in the way
    // One leg of the way: the first from the muzzle (Shot), the rest from where it came out (Pass).
    auto leg = [&](const glm::vec3& from, const glm::vec3& to, bool first, int matter) {
        if (first) events_.push_back({SimEvent::Shot, shot.from, to, shot.dir, shot.shooter, 0.0f});
        else events_.push_back({SimEvent::Pass, from, to, dir, shot.shooter, energy / muzzle, matter});
    };
    auto impact = [&](const glm::vec3& at, const glm::vec3& n, BodyKind kind, Matter m, int side) {
        events_.push_back({SimEvent::Impact, at, at + n, n, -1, static_cast<float>(kind), static_cast<int>(m), side});
    };
    // (The same seed for the same place: a test fired twice sees the same turns.)
    auto seedAt = [](const glm::vec3& p) {
        return static_cast<uint32_t>(static_cast<int>(p.x * 1013.0f)) * 73856093u ^ static_cast<uint32_t>(static_cast<int>(p.y * 1013.0f)) * 19349663u ^
               static_cast<uint32_t>(static_cast<int>(p.z * 1013.0f)) * 83492791u;
    };
    int lastMatter = -1;
    for (int legs = 0; legs < 10 && range > 0.05f; ++legs) {
        const bool first = legs == 0;
        RayHit     hit;
        bool       found = false;
        for (int i = 0; i < 6; ++i) {
            if (!physics_->Raycast(start, start + dir * range, hit, kBulletMask, ignore)) break;
            // The shooter's own body is never in the way of their own muzzle.
            if (hit.tag.kind == BodyKind::RagdollBone && hit.tag.owner == shot.shooter) {
                float travelled = glm::distance(start, hit.point) + 0.06f;
                start += dir * travelled;
                range -= travelled;
                continue;
            }
            // Nor is what anyone carries: in the hand, in a holster or on its strap it is on the layer
            // bullets go through (Layer::Held), and on its strap with the body fallen (jointed to the
            // ragdoll, on the props' layer to lie on the ground) it is the same gun. (A rifle on the
            // back of a body fallen sitting, hunched over, took the round meant for the body.)
            if (hit.tag.kind == BodyKind::Prop && hit.tag.owner >= 0 && hit.tag.owner < static_cast<int>(props_.size()) && props_[static_cast<size_t>(hit.tag.owner)].heldBy >= 0) {
                float travelled = glm::distance(start, hit.point) + 0.02f;
                start += dir * travelled;
                range -= travelled;
                continue;
            }
            found = true;
            break;
        }
        glm::vec3 end = found ? hit.point : start + dir * range;
        // Into water: a splash where it goes in, and it is spent within a metre and a half (a round
        // breaks up or tumbles and stops: water is 800 times as dense as air).
        if (water_) {
            constexpr float kReach = 1.5f;
            const float     d0 = water_->Depth(start), d1 = water_->Depth(end);
            if (d0 < 0.0f && d1 > 0.0f) {
                float lo = 0.0f, hi = 1.0f;
                for (int k = 0; k < 18; ++k) {
                    const float mid = 0.5f * (lo + hi);
                    (water_->Depth(glm::mix(start, end, mid)) > 0.0f ? hi : lo) = mid;
                }
                const glm::vec3 in = glm::mix(start, end, hi);
                events_.push_back({SimEvent::Splash, in, glm::vec3(0.002f, 0.01f, 1.0f), dir, shot.shooter, 300.0f});
                RippleSplash(events_.back());
                if (glm::distance(in, end) > kReach) end = in + dir * kReach, found = false;
            } else if (d0 > 0.0f && glm::distance(start, end) > kReach) {
                end = start + dir * kReach, found = false;
            }
        }
        // Tyres are not physics bodies (wheels are rays): test them by hand, in front of whatever
        // else the bullet would reach.
        for (auto& c : cars_) {
            float t = 1.0f;
            int   w = c->RayWheel(start, end, &t);
            if (w < 0) continue;
            end = start + (end - start) * t;
            WheelState& ws = c->vehicle.Wheel(w);
            ws.burst       = true;
            ws.radiusScale = 0.86f;
            leg(start, end, first, lastMatter);
            events_.push_back({SimEvent::Impact, end, end + kUp, kUp, -1, static_cast<float>(BodyKind::Vehicle), static_cast<int>(Matter::Soft)});
            return;
        }
        leg(start, end, first, lastMatter);
        if (!found) return;
        const float share = EnergyShare(energy, muzzle);
        // What it met, what it is made of and how much of it lies on the round's line.
        Matter      matter = Matter::Hard;
        float       path   = 0.0f;
        glm::vec3   exit = hit.point, exitNormal = -hit.normal;
        bool        slab = false;  // it has a far face the round can come out of
        const int   piece = Breaks().PieceOfBody(hit.body);
        if (piece >= 0) {
            // A pane, a board, a panel (in place or a piece of one lying about): the panel's slab.
            const Breakables::Piece& pc    = Breaks().Pieces()[static_cast<size_t>(piece)];
            const LevelPanel&        panel = Breaks().Panels()[static_cast<size_t>(pc.panel)];
            const Xform              pose  = Breaks().PoseOf(pc, *physics_);
            matter = MatterOf(panel.kind);
            const glm::vec3 face = pose.rot * glm::vec3(0.0f, 0.0f, 1.0f);
            const float     dz   = glm::dot(dir, face);
            if (std::abs(dz) > 1e-3f) {
                const float far_ = glm::dot(pose.pos - hit.point, face) + (dz > 0.0f ? 0.5f : -0.5f) * panel.thickness;
                exit       = hit.point + dir * std::max(far_ / dz, 0.0f);
                exitNormal = dz > 0.0f ? face : -face;
                path       = glm::distance(hit.point, exit);
                slab       = true;
            }
        } else if (hit.tag.kind == BodyKind::World) {
            for (const LevelBox& box : level_.boxes) {
                if (box.body != hit.body) continue;
                matter = MatterOf(box);
                slab   = matter != Matter::Hard && ExitBox(box.center, box.rot, box.half, start, dir, exit, exitNormal, &path);
                break;
            }
        } else if (hit.tag.kind == BodyKind::Vehicle || hit.tag.kind == BodyKind::VehiclePart) {
            matter = Matter::Steel;
            path   = kCarSkin / std::max(-glm::dot(dir, hit.normal), 0.2f);
        }
        impact(hit.point, hit.normal, hit.tag.kind, matter, 0);
        Crossing cross;
        if (options_.bulletsGoThrough && (slab || hit.tag.kind == BodyKind::Vehicle || hit.tag.kind == BodyKind::VehiclePart))
            cross = Cross(matter, hit.normal, dir, path, energy, seedAt(hit.point));
        else
            cross.spent = energy;
        // What the round does to what it met.
        if (piece >= 0) {
            if (!Breaks().Pieces()[static_cast<size_t>(piece)].loose) Breaks().Strike(hit.body, hit.point, dir, cross.spent, *physics_);
            else physics_->ApplyImpulse(hit.body, dir * shot.weapon.impulse * share * 0.3f, hit.point);
        } else if (hit.tag.kind == BodyKind::Prop || hit.tag.kind == BodyKind::VehiclePart) {
            physics_->ApplyImpulse(hit.body, dir * shot.weapon.impulse * share, hit.point);
        } else if (hit.tag.kind == BodyKind::Vehicle && hit.tag.owner >= 0 && hit.tag.owner < static_cast<int>(cars_.size())) {
            cars_[static_cast<size_t>(hit.tag.owner)]->OnBullet(hit.point, dir);
            physics_->ApplyImpulse(hit.body, dir * shot.weapon.impulse * share, hit.point);
        } else if (hit.tag.kind == BodyKind::RagdollBone && hit.tag.owner >= 0 && hit.tag.owner < static_cast<int>(characters_.size())) {
            HitInfo h;
            h.part    = hit.tag.part;
            h.point   = hit.point;
            h.dir     = dir;
            // (What it went through on the way took its share of the round's force.)
            h.impulse = shot.weapon.impulse * share;
            // A bullet in the head kills; in a limb it hurts less than in the trunk.
            h.damage  = shot.weapon.damage * share * (hit.tag.part == Ragdoll::Head ? 5.0f : (Ragdoll::IsArm(hit.tag.part) || Ragdoll::IsLeg(hit.tag.part)) ? 0.7f : 1.0f);
            h.bullet  = true;
            // Where it comes out: the body's far side on the bullet's line, found by looking back
            // along it from beyond. Through as much of a body as the round has the force for (a
            // rifle's through a trunk, a pistol's through most of one, a pellet's through an arm).
            glm::vec3 out = hit.point;
            {
                glm::vec3 from = hit.point + dir * 0.8f;
                for (int i = 0; i < 4; ++i) {
                    RayHit back;
                    if (!physics_->Raycast(from, hit.point, back, kBulletMask)) break;
                    if (back.tag.kind == BodyKind::RagdollBone && back.tag.owner == hit.tag.owner) {
                        const float through = glm::dot(back.point - hit.point, dir);
                        if (through > 0.02f && through <= (0.10f + 0.008f * shot.weapon.damage) * share) out = back.point;
                        break;
                    }
                    from = back.point - dir * 0.03f;  // (something else stands behind them: past it)
                    if (glm::dot(from - hit.point, dir) <= 0.03f) break;
                }
            }
            characters_[hit.tag.owner]->OnHit(h);
            events_.push_back({SimEvent::Hit, hit.point, out, dir, hit.tag.owner, h.damage});
            if (police_ && hit.tag.owner == 0 && shot.shooter > 0) police_->Struck(shot.shooter);
            if (hit.tag.owner > 0) brains_[hit.tag.owner - 1].alarm = 5.0f;
            return;
        }
        if (cross.result != Crossing::Through) return;
        energy     = cross.left;
        lastMatter = static_cast<int>(matter);
        if (hit.tag.kind == BodyKind::Vehicle) {
            // Into the car: the far side, found by looking back along the way from beyond it; on
            // the way there, whoever sits inside. Through the far side as through the near one.
            const int car = hit.body;
            glm::vec3 inside = hit.point + cross.dir * 0.01f;
            dir              = cross.dir;
            RayHit    far_;
            bool      farFound = false;
            {
                glm::vec3 from = inside + dir * 8.0f;
                for (int i = 0; i < 6; ++i) {
                    RayHit back;
                    if (!physics_->Raycast(from, inside, back, Layer::Vehicle)) break;
                    if (back.body == car) {
                        far_ = back, farFound = true;
                        break;
                    }
                    from = back.point - dir * 0.01f;
                }
            }
            if (!farFound) return;
            RayHit who;
            if (physics_->Raycast(inside, far_.point - dir * 0.01f, who, kBulletMask & ~Layer::Vehicle)) {
                // Someone (something) inside: the next leg goes to it, past the car's own shell.
                range -= glm::distance(start, inside);
                start  = inside;
                ignore = car;
                continue;
            }
            // (The far side's normal faces out, the way the round goes: from inside it is met square on
            // where the two agree.)
            const float    skin = kCarSkin / std::max(glm::dot(dir, far_.normal), 0.2f);
            const Crossing out_ = Cross(Matter::Steel, -far_.normal, dir, skin, energy, seedAt(far_.point));
            events_.push_back({SimEvent::Pass, inside, far_.point, dir, shot.shooter, energy / muzzle, static_cast<int>(Matter::Steel)});
            if (out_.result != Crossing::Through) return;
            impact(far_.point, far_.normal, BodyKind::Vehicle, Matter::Steel, 1);
            energy = out_.left;
            dir    = out_.dir;
            range -= glm::distance(start, far_.point);
            start  = far_.point + dir * 0.01f;
            ignore = car;
            continue;
        }
        // Out of the far face: a hole there too, and on it goes, turned.
        impact(exit, exitNormal, hit.tag.kind, matter, 1);
        dir    = cross.dir;
        range -= glm::distance(start, exit);
        start  = exit + dir * 0.002f;
        ignore = -1;
    }
}

// ------------------------------------------------------------------------------------------
// Fists
// ------------------------------------------------------------------------------------------
// A fist's path this tick (its knuckles' sphere from `from` to `to`) against every head's hitbox:
// the first head it meets on the way takes the punch. Only a head: the trunk, the arms and the
// rest of the body are not struck by it.
MeleeResult Simulation::Strike(const MeleeStrike& s) {
    MeleeResult     best;
    float           first = 2.0f;
    const glm::vec3 d     = s.to - s.from;
    for (size_t i = 0; i < characters_.size(); ++i) {
        const Character* c = characters_[i].get();
        if (!c || static_cast<int>(i) == s.striker || c->State() == BodyState::Vehicle) continue;
        glm::vec3 ha, hb;
        float     radius;
        if (!c->HeadVolume(ha, hb, radius)) continue;
        const float reach = radius + s.radius;
        // Closest the path comes to the head's core, then where along it they first touch (the path
        // in sixteenths: a fist covers some 10 cm a tick, so to within a centimetre).
        const float gap = SegmentDistance(s.from, s.to, ha, hb);
        if (gap > reach) continue;
        float in = 1.0f;
        for (int k = 0; k <= 16; ++k) {
            const float     u = static_cast<float>(k) / 16.0f;
            const glm::vec3 q = s.from + d * u;
            if (glm::distance(q, ClosestOnSegment(q, ha, hb)) <= reach) {
                in = u;
                break;
            }
        }
        if (in >= first) continue;
        first           = in;
        best.target     = static_cast<int>(i);
        best.depth      = reach - gap;
        const glm::vec3 at   = s.from + d * in;
        const glm::vec3 core = ClosestOnSegment(at, ha, hb);
        best.point      = core + SafeNormalize(at - core, -SafeNormalize(d, kFwd)) * radius;
    }
    if (best.target < 0) return best;
    HitInfo h;
    h.part    = Ragdoll::Head;
    h.point   = best.point;
    h.dir     = SafeNormalize(d, characters_[static_cast<size_t>(best.target)]->Position() - characters_[static_cast<size_t>(s.striker)]->Position());
    h.impulse = s.impulse;
    h.damage  = s.damage;
    h.bullet  = false;
    characters_[static_cast<size_t>(best.target)]->OnPunched(h, s.move);
    SimEvent e{SimEvent::Punch, best.point, best.point, h.dir, best.target, s.impulse};
    e.side   = s.move;
    e.matter = s.striker;
    events_.push_back(e);
    if (police_ && best.target == 0 && s.striker > 0) police_->Struck(s.striker);
    if (best.target > 0 && static_cast<size_t>(best.target - 1) < brains_.size()) brains_[static_cast<size_t>(best.target - 1)].alarm = 5.0f;
    return best;
}

// ------------------------------------------------------------------------------------------
// Grenades
// ------------------------------------------------------------------------------------------
void Simulation::Launch(const BulletShot& shot) {
    if (shot.weapon.firesProps) {
        FireProp(shot);
        return;
    }
    Grenade g;
    g.serial  = ++grenadeSerial_;
    g.shooter = shot.shooter;
    g.pos     = shot.from;
    g.vel     = shot.dir * shot.weapon.launchSpeed;
    g.weapon  = shot.weapon;
    grenades_.push_back(g);
    events_.push_back({SimEvent::Shot, shot.from, shot.from + shot.dir * 0.4f, shot.dir, shot.shooter, 0.0f});
}

void Simulation::SetPropGunLoad(int load) {
    const int n  = static_cast<int>(PropLibrary::GunLoads().size());
    propGunLoad_ = ((load % n) + n) % n;
}

// A round of the test gun: the loaded prop put just past the muzzle (short of a wall there), its
// local +Z along the flight, at the gun's speed plus the shooter's own. It clears the shooter's
// body first, as a throw does; then it is a prop like any other: it hurts what it lands on by its
// weight and speed, can be picked up or pushed, and stays.
void Simulation::FireProp(const BulletShot& shot) {
    const PropDef&  def   = PropLibrary::GunLoads()[static_cast<size_t>(propGunLoad_)].def;
    const glm::vec3 dir   = SafeNormalize(shot.dir, kFwd);
    const float     reach = def.shape.type == ShapeDesc::Sphere ? def.shape.radius : def.shape.half.z;
    float           ahead = reach + 0.03f;
    RayHit          wall;
    const float     look  = ahead + reach;
    if (physics_->Raycast(shot.from, shot.from + dir * look, wall, Layer::Static | Layer::Vehicle)) ahead = std::min(ahead, wall.fraction * look - reach - 0.02f);
    const Xform pose{shot.from + dir * ahead, FromTo(kFwd, dir)};
    int         idx = -1;
    if (static_cast<int>(firedProps_.size()) >= kMaxFired) {
        for (size_t i = 0; i < firedProps_.size(); ++i) {
            const Prop& old = props_[static_cast<size_t>(firedProps_[i])];
            if (old.heldBy >= 0 || old.inBag) continue;
            idx = firedProps_[i];
            firedProps_.erase(firedProps_.begin() + static_cast<long>(i));
            break;
        }
    }
    if (idx < 0) {
        idx = AddProp(def, pose);
    } else {
        Prop& old = props_[static_cast<size_t>(idx)];
        if (old.ignoreBody >= 0) physics_->IgnorePair(old.body, old.ignoreBody, false);
        for (int b : old.ignoreMore) physics_->IgnorePair(old.body, b, false);
        physics_->RemoveBody(old.body);
        Prop p;
        p.def   = def;
        p.spawn = pose;
        p.body  = physics_->AddBody(def.shape, pose, def.mass, Layer::Prop, kPropMask, {BodyKind::Prop, idx, -1}, def.friction, def.restitution);
        old     = p;
        propPrevVel_[static_cast<size_t>(idx)]     = glm::vec3(0.0f);
        propHitCooldown_[static_cast<size_t>(idx)] = 0.0f;
    }
    firedProps_.push_back(idx);
    Prop&     p   = props_[static_cast<size_t>(idx)];
    glm::vec3 vel = dir * shot.weapon.launchSpeed;
    if (Character* c = GetCharacter(shot.shooter)) {
        p.noCollideTimer = 0.3f;
        p.ignoreBody     = c->Mover().BodyId();
        physics_->IgnorePair(p.body, p.ignoreBody, true);
        for (const auto& part : c->GetRagdoll().Parts()) {
            if (part.body < 0) continue;
            physics_->IgnorePair(p.body, part.body, true);
            p.ignoreMore.push_back(part.body);
        }
        vel += c->Mover().Velocity();
    }
    physics_->SetVelocity(p.body, vel, glm::vec3(0.0f));
    events_.push_back({SimEvent::Shot, shot.from, shot.from + dir * 0.4f, dir, shot.shooter, 0.0f});
}

void Simulation::UpdateGrenades(float dt) {
    for (size_t i = 0; i < blasts_.size();) {
        blasts_[i].age += dt;
        if (blasts_[i].age > kBlastShown) blasts_.erase(blasts_.begin() + static_cast<long>(i));
        else ++i;
    }
    for (size_t i = 0; i < grenades_.size();) {
        Grenade g    = grenades_[i];  // (a copy: a burst may add to the list)
        bool    gone = false;
        // In steps short enough that it does not pass through a thin wall between two of them.
        const int   steps = std::max(1, static_cast<int>(std::ceil(glm::length(g.vel) * dt / 0.25f)));
        const float h     = dt / static_cast<float>(steps);
        for (int s = 0; s < steps && !gone; ++s) {
            g.age += h;
            if (g.age >= g.weapon.fuse) {
                gone = true;
                Explode(g.pos, g.weapon.blastRadius, g.weapon.damage, g.weapon.impulse, g.shooter);
                break;
            }
            g.vel.y += physics_->Gravity() * h;
            glm::vec3 next = g.pos + g.vel * h;
            RayHit    hit;
            bool      met = false;
            glm::vec3 from = g.pos;
            for (int tries = 0; tries < 4; ++tries) {
                // (A ray of a few metres, cut at the step's length.)
                const float     len  = glm::distance(from, next);
                const glm::vec3 along = len > 1e-5f ? (next - from) / len : glm::vec3(0.0f, -1.0f, 0.0f);
                const bool any = physics_->Raycast(from, from + along * std::max(len, 4.0f), hit, kBulletMask);
                // (5 cm past the step still counts: met a hair beyond it, the next step would start under
                // the surface, where no ray finds it.)
                if (!any || glm::distance(from, hit.point) > len + 0.05f) break;
                // (Met from behind: the side of the next floor tile, seen from inside the seam between
                // two. Not a thing in its way; taking it for one put the round inside the tile.)
                if (glm::dot(hit.normal, along) > 0.0f) break;
                // The one who fired it is not in its way as it leaves the barrel.
                if (hit.tag.kind == BodyKind::RagdollBone && hit.tag.owner == g.shooter && g.age < 0.3f) {
                    from = hit.point + SafeNormalize(next - from, kUp) * 0.08f;
                    if (glm::dot(next - from, g.vel) <= 0.0f) break;
                    continue;
                }
                met = true;
                break;
            }
            if (!met && g.vel.y < 0.0f) {
                // Never through a floor it is over. A ray along its way can go down the hairline
                // between two tiles of the ground, or start a hair under a surface it has just come
                // off, and be told of nothing: the round then fell out of the world, and burst
                // eight metres under the feet of whoever it should have hurt. So, straight down
                // as well: a floor between where it is and where it would be is met.
                const glm::vec3 above(next.x, std::max(g.pos.y, next.y) + 0.05f, next.z);
                RayHit          floor;
                if (physics_->Raycast(above, {next.x, next.y - 0.02f, next.z}, floor, Layer::Static) && floor.normal.y > 0.5f) hit = floor, met = true;
            }
            if (!met) {
                g.flown += glm::distance(g.pos, next);
                g.pos = next;
                continue;
            }
            g.flown += glm::distance(g.pos, hit.point);
            if (!g.dud && g.flown >= g.weapon.armDistance) {
                gone = true;
                Explode(hit.point + hit.normal * 0.05f, g.weapon.blastRadius, g.weapon.damage, g.weapon.impulse, g.shooter);
                break;
            }
            // Not armed yet: it comes off what it met, as a lump of metal does, and lies there.
            g.dud = true;
            const glm::vec3 n = hit.normal;
            const float     into = glm::dot(g.vel, n);
            if (-into > 1.0f) events_.push_back({SimEvent::Bounce, hit.point, hit.point, n, g.shooter, -into});
            if (hit.tag.kind == BodyKind::Prop || hit.tag.kind == BodyKind::VehiclePart) physics_->ApplyImpulse(hit.body, g.vel * 0.23f, hit.point);
            if (hit.tag.kind == BodyKind::RagdollBone && hit.tag.owner >= 0 && hit.tag.owner < static_cast<int>(characters_.size())) {
                HitInfo hh;
                hh.part = hit.tag.part, hh.point = hit.point, hh.dir = SafeNormalize(g.vel, kFwd), hh.impulse = 0.23f * glm::length(g.vel), hh.damage = 8.0f, hh.bullet = false;
                characters_[static_cast<size_t>(hit.tag.owner)]->OnHit(hh);
            }
            g.vel = (g.vel - n * into) * 0.55f - n * (into * 0.30f);
            g.pos = hit.point + n * 0.03f;
            events_.push_back({SimEvent::Thump, hit.point, hit.point, n, -1, 0.0f});
        }
        if (g.pos.y < -200.0f) gone = true;
        // (The list may have grown; this one is still at i.)
        if (gone) grenades_.erase(grenades_.begin() + static_cast<long>(i));
        else grenades_[i] = g, ++i;
    }
}

void Simulation::Explode(const glm::vec3& at, float radius, float damage, float impulse, int shooter) {
    if (radius <= 0.0f) return;
    events_.push_back({SimEvent::Explosion, at, at + kUp, kUp, shooter, radius});
    if (police_) police_->Blast(at, radius);
    Blast b;
    b.serial = ++grenadeSerial_, b.pos = at, b.radius = radius;
    blasts_.push_back(b);
    // How much of it gets to a point: all at the middle, none at the edge, and none behind a wall.
    auto reaches = [&](const glm::vec3& p) {
        const float d = glm::distance(at, p);
        if (d >= radius) return 0.0f;
        RayHit hit;
        if (d > 0.1f && physics_->Raycast(at, at + (p - at) * ((d - 0.05f) / d), hit, Layer::Static)) return 0.0f;
        const float k = 1.0f - d / radius;
        return k * k;
    };
    // Outwards, and up off the ground: a burst on the ground throws things up.
    auto away = [&](const glm::vec3& p) { return SafeNormalize(SafeNormalize(p - at, kUp) + kUp * 0.45f, kUp); };
    for (size_t i = 0; i < characters_.size(); ++i) {
        Character&  c = *characters_[i];
        const float k = std::max(reaches(c.ChestWorld()), reaches(c.Position() + kUp * 0.3f));
        if (k <= 0.0f) continue;
        HitInfo h;
        h.part    = Ragdoll::Torso;
        h.point   = c.ChestWorld();
        h.dir     = away(c.ChestWorld());
        h.impulse = impulse * k;
        h.damage  = damage * k;
        h.bullet  = false;
        c.OnHit(h);
        events_.push_back({SimEvent::Hit, h.point, h.point, h.dir, static_cast<int>(i), h.damage});
        if (i > 0 && i - 1 < brains_.size()) brains_[i - 1].alarm = 6.0f;
    }
    // (Someone near enough to hear it is alarmed too.)
    for (size_t i = 1; i < characters_.size() && i - 1 < brains_.size(); ++i) {
        if (glm::distance(characters_[i]->Position(), at) < radius * 4.0f) brains_[i - 1].alarm = std::max(brains_[i - 1].alarm, 6.0f);
    }
    for (Prop& p : props_) {
        if (p.body < 0 || p.heldBy >= 0 || p.inBag) continue;
        const glm::vec3 pos = physics_->GetPose(p.body).pos;
        const float     k   = reaches(pos);
        if (k <= 0.0f) continue;
        // A light thing is thrown at up to 14 m/s; a heavy one takes what a person would.
        const float j = std::min(p.def.mass * 14.0f, impulse) * k;
        physics_->ApplyImpulse(p.body, away(pos) * j, pos + glm::vec3(0.03f, -0.05f, 0.02f));
    }
    for (auto& car : cars_) {
        const Xform     pose  = car->vehicle.BodyPose();
        // (To the nearest of the car's middle and its two ends: a car is long.)
        glm::vec3       closest = pose.pos;
        for (float z : {-1.6f, 1.6f}) {
            const glm::vec3 end = pose.Apply(glm::vec3(0.0f, 0.0f, z));
            if (glm::distance(end, at) < glm::distance(closest, at)) closest = end;
        }
        const float k = reaches(closest + kUp * 0.3f);
        if (k <= 0.0f) continue;
        const glm::vec3 dir = away(closest);
        const float     j   = impulse * 9.0f * k;
        physics_->ApplyImpulse(car->vehicle.Body(), dir * j, closest);
        car->OnImpact(closest - dir * 0.6f, dir, j, -1, time_);
        // The tyres closest it burst.
        if (const int w = car->RayWheel(at, closest); w >= 0 && k > 0.25f) {
            WheelState& ws = car->vehicle.Wheel(w);
            ws.burst       = true;
            ws.radiusScale = 0.86f;
        }
    }
    for (Debris& d : debris_) {
        const glm::vec3 pos = physics_->GetPose(d.body).pos;
        const float     k   = reaches(pos);
        if (k > 0.0f) physics_->ApplyCentralImpulse(d.body, away(pos) * (0.02f * 12.0f * k));
    }
}

void Simulation::ProcessContacts() {
    for (const auto& e : physics_->Contacts()) {
        BodyTag ta = physics_->Tag(e.bodyA), tb = physics_->Tag(e.bodyB);
        int     propBody = -1, charId = -1, propIndex = -1;
        // A character is hit on its capsule or on one of its body volumes, whichever the object
        // reaches first (arms held away from the body are outside the capsule).
        auto person = [](const BodyTag& t) { return t.kind == BodyKind::Character || t.kind == BodyKind::RagdollBone; };
        if (ta.kind == BodyKind::Prop && person(tb)) {
            propBody  = e.bodyA;
            propIndex = ta.owner;
            charId    = tb.owner;
        } else if (tb.kind == BodyKind::Prop && person(ta)) {
            propBody  = e.bodyB;
            propIndex = tb.owner;
            charId    = ta.owner;
        } else {
            continue;
        }
        if (propIndex < 0 || propIndex >= static_cast<int>(props_.size()) || charId < 0 || charId >= static_cast<int>(characters_.size())) continue;
        const Prop& prop = props_[propIndex];
        if (prop.heldBy >= 0 || propHitCooldown_[propIndex] > 0.0f) continue;
        // Only something that was flying at the character counts as a hit; a crate the
        // character walked into does not.
        glm::vec3  v     = propPrevVel_[propIndex];
        Character& c     = *characters_[charId];
        glm::vec3  toChr = c.ChestWorld() - physics_->GetPose(propBody).pos;
        float      speed = glm::length(v);
        if (speed < 2.5f || glm::dot(v, toChr) <= 0.0f) continue;
        HitInfo h;
        h.point   = e.point;
        h.dir     = v / speed;
        h.impulse = prop.def.mass * speed;
        h.damage  = h.impulse * 0.45f * prop.def.harm;
        h.bullet  = false;
        h.physical = c.GetRagdoll().Simulated();  // a physical body has already taken the blow
        // Which part of the body is closest to the contact?
        float best = 1e9f;
        const auto& parts = c.GetRagdoll().Parts();
        for (int i = 0; i < static_cast<int>(parts.size()); ++i) {
            float d = glm::distance(c.GetRagdoll().PartPose(i).pos, e.point);
            if (d < best) {
                best   = d;
                h.part = i;
            }
        }
        c.OnHit(h);
        propHitCooldown_[propIndex] = 0.4f;
        events_.push_back({SimEvent::Thump, e.point, e.point, h.dir, charId, h.impulse});
        if (charId > 0) brains_[charId - 1].alarm = 5.0f;
    }
}

// Objects in flight are also swept along the stretch they covered this step. A light, fast thing
// can be stopped at a character's capsule, or cross a thin limb, without the solver ever
// reporting the contact that matters: who was hit, where, and how hard.
void Simulation::ProcessFlying(float dt) {
    for (size_t i = 0; i < props_.size(); ++i) {
        const Prop& prop = props_[i];
        glm::vec3   v    = propPrevVel_[i];
        float       speed = glm::length(v);
        if (prop.heldBy >= 0 || prop.body < 0 || propHitCooldown_[i] > 0.0f || speed < 2.0f) continue;
        glm::vec3 at     = physics_->GetPose(prop.body).pos;
        float     radius = std::clamp(prop.def.shape.type == ShapeDesc::Sphere ? prop.def.shape.radius : std::min({prop.def.shape.half.x, prop.def.shape.half.y, prop.def.shape.half.z}), 0.03f, 0.2f);
        RayHit    hit;
        // Two steps ahead: a body that is to take the blow physically has to be physical when it lands.
        // A standing character is wrapped in its capsule, which a thing aimed at the body meets first.
        // The sweep starts from the middle of the thing: a long one (a plank, the test ram) reaches
        // the body with its end, so the sweep goes that much further.
        float reach = 0.0f;
        if (prop.def.shape.type == ShapeDesc::Box) {
            glm::vec3 local = glm::abs(glm::conjugate(physics_->GetPose(prop.body).rot) * (v / speed));
            reach           = std::max(glm::dot(local, prop.def.shape.half) - radius, 0.0f);
        }
        if (!physics_->SweepSphere(at - v * dt, at + v * (2.0f * dt + reach / speed), radius, hit, Layer::Ragdoll | Layer::Character, prop.body)) continue;
        if ((hit.tag.kind != BodyKind::RagdollBone && hit.tag.kind != BodyKind::Character) || hit.tag.owner < 0 ||
            hit.tag.owner >= static_cast<int>(characters_.size()))
            continue;
        if (hit.tag.kind == BodyKind::Character) {
            // The part of the body nearest to where it lands.
            const Ragdoll& rd   = characters_[static_cast<size_t>(hit.tag.owner)]->GetRagdoll();
            float          best = 1e9f;
            for (int j = 0; j < Ragdoll::PartCount; ++j) {
                float d = glm::distance(rd.PartPose(j).pos, hit.point);
                if (d < best) best = d, hit.tag.part = j;
            }
        }
        // Its own thrower's arm, while it is still clearing the body.
        if (prop.noCollideTimer > 0.0f && prop.ignoreBody == characters_[static_cast<size_t>(hit.tag.owner)]->Mover().BodyId()) continue;
        Character& c = *characters_[static_cast<size_t>(hit.tag.owner)];
        HitInfo    h;
        h.point   = hit.point;
        h.dir     = v / speed;
        h.impulse = prop.def.mass * speed;
        h.damage  = h.impulse * 0.45f * prop.def.harm;
        h.bullet  = false;
        h.part    = hit.tag.part;
        h.physical = true;  // it lands on the body itself in a moment
        c.OnHit(h);
        propHitCooldown_[i] = 0.4f;
        events_.push_back({SimEvent::Thump, hit.point, hit.point, h.dir, hit.tag.owner, h.impulse});
        if (hit.tag.owner > 0) brains_[static_cast<size_t>(hit.tag.owner - 1)].alarm = 5.0f;
    }
}

// ------------------------------------------------------------------------------------------
CharacterInput Simulation::NpcInput(int index, float dt) {
    Character&     c = *characters_[index + 1];
    NpcBrain&      b = brains_[index];
    if (b.behaviour == NpcBehaviour::Police && police_) return police_->Input(index + 1, dt);
    CharacterInput in;
    in.aimDir   = c.Forward();
    in.aimPoint = c.HeadWorld() + c.Forward() * 10.0f;
    b.alarm     = std::max(0.0f, b.alarm - dt);

    Character& player   = Player();
    glm::vec3  toPlayer = player.HeadWorld() - c.HeadWorld();
    if (glm::length(toPlayer) < (b.alarm > 0.0f ? 30.0f : 6.5f)) {
        in.hasLookPoint = true;
        in.lookPoint    = player.HeadWorld();
    }
    // What it notices, and what it does about it (sim/Mind.h): a weapon on it, shots near it, a car
    // coming at it. Out of a car's way, whoever it is. Then: the ones it frightens run from the
    // player and get down once they are far off or have nowhere left to run; the bold and the
    // hot-tempered stand where they are and look at them.
    if (options_.npcsReact && c.Alive() && c.State() == BodyState::Locomotion && !c.InVehicle()) {
        Settle(b.who, b.how, 0.03f, false, dt);
        b.dodgeIn -= dt;
        const float on = percept::AimedAt(player, player.HeadWorld(), camera_.Forward(), c, *physics_);
        b.aimedFor     = on > 0.0f ? b.aimedFor + dt : std::max(b.aimedFor - dt, 0.0f);
        if (on > 0.0f) Feel(b.who, b.how, Stimulus::AimedAt, on * dt);
        if (b.dodgeFor <= 0.0f && b.dodgeIn <= 0.0f) {
            for (const auto& car : cars_) {
                float     t = 0.0f;
                glm::vec3 aside;
                if (!percept::CarComing(*car, c.Position(), *physics_, 1.5f, t, aside)) continue;
                b.dodgeFor = 0.85f, b.dodgeIn = 2.2f, b.dodgeDir = aside;
                ++b.dodges;
                Feel(b.who, b.how, Stimulus::CarComing);
                break;
            }
        }
        if (b.dodgeFor > 0.0f) {
            b.dodgeFor -= dt;
            in.move   = b.dodgeDir;
            in.sprint = true;
            return in;
        }
        const bool scared = b.how.fear > 0.3f || b.aimedFor > Reaction(b.who, b.how);
        if (scared && Drive(b.who, b.how) < 0.1f) {
            if (b.fleeFor <= 0.0f) ++b.fled;
            b.fleeFor = 4.0f;
        } else if (scared && !b.fleeing && b.fleeFor <= 0.0f) {
            ++b.stood, b.fleeing = true;  // (counted once: it stands its ground)
        }
        if (b.fleeFor > 0.0f) {
            b.fleeFor -= dt;
            const glm::vec3 from = c.Position() + kUp * 0.9f, away = SafeNormalize(Flatten(c.Position() - player.Position()), -c.Forward());
            RayHit          hit;
            const bool      wall = physics_->Raycast(from, from + away * 1.6f, hit, Layer::Static | Layer::Vehicle | Layer::Prop);
            in.hasLookPoint = true, in.lookPoint = player.HeadWorld();
            if (glm::length(Flatten(c.Position() - player.Position())) < 24.0f && !wall) {
                in.move   = away;
                in.sprint = true;
            } else {
                if (!c.Crouched()) ++b.cowered;
                in.crouch = true;
            }
            return in;
        }
        b.fleeing = b.fleeing && scared;
    }
    if (!c.Alive() || c.State() != BodyState::Locomotion || b.alarm > 0.0f) return in;

    auto walkTo = [&](const glm::vec3& target, float stopAt) {
        glm::vec3 d = Flatten(target - c.Position());
        if (glm::length(d) <= stopAt) return true;
        in.move = glm::normalize(d);
        in.walk = true;
        return false;
    };
    if (b.behaviour == NpcBehaviour::Patrol && !b.waypoints.empty()) {
        if (b.wait > 0.0f) {
            b.wait -= dt;
        } else if (walkTo(b.waypoints[b.next], 0.35f)) {
            b.wait = 1.6f;
            b.next = (b.next + 1) % static_cast<int>(b.waypoints.size());
        }
    } else {
        // Stand at the post; walk back to it after being shoved or knocked down.
        walkTo(b.home, 0.5f);
    }
    return in;
}

// ------------------------------------------------------------------------------------------
// ---- Water ----------------------------------------------------------------------------------------

bool Simulation::WaterAt(const glm::vec3& from, float& surface, float& bottom) {
    if (!water_ || !water_->Surface(from.x, from.z, surface)) return false;
    // The bottom: the first thing that stays put straight down (not a crate floating by).
    RayHit g;
    bottom = physics_->Raycast(from, from - kUp * 80.0f, g, Layer::Static | Layer::Vehicle) ? g.point.y : from.y - 80.0f;
    return true;
}

void Simulation::WaterInput(const Character& c, CharacterInput& in) const {
    if (!water_ || c.InVehicle() || c.Swimming()) return;  // (swimming: CharacterSwim.cpp)
    const float d = water_->Depth(c.Position());
    if (d <= 0.15f) return;
    // Wading: the water's weight on the legs slows a step more the deeper it is; chest deep, one
    // gets on at a slow swimmer's pace. No running, no jumping out of it, no crouching with the
    // head under.
    const float t = std::clamp((d - 0.15f) / 1.0f, 0.0f, 1.0f);
    in.move *= 1.0f - 0.62f * t * t * (3.0f - 2.0f * t);
    if (d > 0.55f) in.sprint = false;
    if (d > 0.9f) in.jump = false, in.crouch = false;
}

// ---- Ripples, foam and spray -------------------------------------------------------------------
// Each splash: the energy it brings down into the water (half its mass by its speed in, squared)
// makes a crater with a rim, white water and a crown of spray with a jet after it, each its share
// (WaterRipples::Impact, WaterSpray::Impact). A round spends nearly all of its ~500 J under the
// water; some 20 J of it at the surface: a small ring, a fleck of white and a thin plume.
void Simulation::RippleSplash(const SimEvent& e) {
    if (!ripples_ || e.type != SimEvent::Splash) return;
    if (e.b.z > 0.5f) {
        ripples_->Impact(e.a, 0.03f, 20.0f);
        if (spray_) spray_->Shot(e.a, e.normal);
        return;
    }
    const float r      = std::clamp(std::sqrt(std::max(e.b.x, 0.0f) / 3.14159265f), 0.08f, 3.0f);
    const float v      = std::max(e.value, 0.0f);
    const float energy = 0.5f * std::max(e.b.y, 0.05f) * v * v;
    ripples_->Impact(e.a, r, energy);
    if (spray_) spray_->Impact(e.a, r, energy, v);
}

void Simulation::UpdateRipples(float dt) {
    if (!water_ || !ripples_ || dt <= 0.0f) return;
    // The square follows the eye. Over each new cell: the water's surface at rest, and the ground
    // under it (a ray down from over the surface: land, or a deck, over the water is no water).
    const glm::vec3 focus = rippleFocusSet_ ? rippleFocus_ : camera_.Position();
    ripples_->Follow(focus.x, focus.z, [&](float x, float z, float& surface, float& ground) {
        const int vi = water_->VolumeAt(x, z);
        if (vi < 0) return false;
        surface = water_->Volumes()[static_cast<size_t>(vi)].level;
        RayHit hit;
        if (!physics_->Raycast({x, surface + 40.0f, z}, {x, surface - 60.0f, z}, hit, Layer::Static)) {
            ground = surface - 60.0f;
            return true;
        }
        ground = hit.point.y;
        return hit.point.y < surface;
    });
    {
        const int vi = water_->VolumeAt(focus.x, focus.z);
        ripples_->SetCurrent(vi >= 0 ? water_->Volumes()[static_cast<size_t>(vi)].current : glm::vec2(0.0f));
    }
    // Whatever floats or sinks through the surface (crates, cars, a body gone limp: its bones), and
    // the spray off it where it goes through fast.
    for (const WaterTouch& t : water_->Touches()) {
        ripples_->Touch(t.point, t.vel, t.area, t.dip, dt);
        // (Going along through it: going in hard is the splash's.)
        if (spray_) spray_->Wade(t.point, glm::vec3(t.vel.x, 0.0f, t.vel.z), t.area, t.dip, dt);
    }
    // People on their feet: each bone at the surface, at the speed it goes through the water (the
    // legs wading, the arms of one treading water, the chest pushing through it).
    static constexpr float kPartArea[Ragdoll::PartCount] = {0.10f, 0.10f, 0.04f, 0.02f, 0.02f, 0.015f, 0.015f, 0.05f, 0.05f, 0.035f, 0.035f, 0.03f, 0.03f, 0.10f, 0.012f, 0.012f};
    rippleBones_.resize(characters_.size());
    for (size_t i = 0; i < characters_.size(); ++i) {
        Character&                c   = *characters_[i];
        std::vector<glm::vec3>&   was = rippleBones_[i];
        const BodyState           st  = c.State();
        const glm::vec3           at  = c.Position();
        float                     top = 0.0f;
        if (c.InVehicle() || st == BodyState::Ragdoll || st == BodyState::Dead || !water_->Surface(at.x, at.z, top) || at.y > top + 0.2f || at.y < top - 2.8f) {
            was.clear();
            continue;
        }
        const bool fresh = was.size() != static_cast<size_t>(Ragdoll::PartCount);
        was.resize(static_cast<size_t>(Ragdoll::PartCount));
        for (int k = 0; k < Ragdoll::PartCount; ++k) {
            const glm::vec3 p    = c.GetRagdoll().BoneWorld(k).pos;
            const glm::vec3 prev = was[static_cast<size_t>(k)];
            was[static_cast<size_t>(k)] = p;
            // (Faster than 18 m/s, or more than 30 cm in a step: put somewhere else, not going through
            // the water. Falling in faster than that is the splash's.)
            if (fresh || glm::length(p - prev) > std::max(0.3f, 18.0f * dt)) continue;
            float s = 0.0f;
            if (!water_->Surface(p.x, p.z, s)) continue;
            const float dip = 1.0f - std::abs(s - p.y) / 0.3f;
            if (dip <= 0.0f) continue;
            const glm::vec3 vel = (p - prev) / dt - water_->Flow(glm::vec3(p.x, s, p.z));
            ripples_->Touch(glm::vec3(p.x, s, p.z), vel, kPartArea[k], dip, dt, false);
            // (Spray off what goes along through the water. A leg plunging in throws up the splash's
            // crown, not a film torn off its front; one lifted out drains.)
            if (spray_) spray_->Wade(glm::vec3(p.x, s, p.z), glm::vec3(vel.x, 0.0f, vel.z), kPartArea[k], dip, dt);
        }
    }
    ripples_->Step(dt);
    // The spray flies; what comes down onto the water dimples it. (Within the ripples' square, where
    // its cells say there is no water, the beach or a rock, it is gone into the sand.)
    if (spray_) {
        const glm::vec4 rect = ripples_->Rect();
        spray_->Step(
            dt,
            [&](float x, float z, float& surface) {
                if (!water_->Surface(x, z, surface)) return false;
                const float u = (x - rect.x) * rect.z, w = (z - rect.y) * rect.w;
                if (u > 0.0f && u < 1.0f && w > 0.0f && w < 1.0f && ripples_->WaterDepth(x, z) <= 0.0f) return false;
                surface += ripples_->Height(x, z);
                return true;
            },
            [&](const glm::vec3& at, float mass, float speed) { ripples_->Drop(at, mass, speed); });
    }
}

void Simulation::UpdateWater(float dt) {
    if (!water_) return;
    // What went in fast enough to throw water up. Each part throws up the water where it went in,
    // with its own weight. A person's bones going in one after another are one body falling in: for
    // the game (the sound, the count) one splash, as heavy as a person.
    splashedAt_.resize(characters_.size(), -1e9);
    for (const WaterSplash& s : water_->TakeSplashes()) {
        const BodyTag tag = physics_->Tag(s.body);
        const int     who = tag.kind == BodyKind::RagdollBone ? tag.owner : -1;
        SimEvent      e{SimEvent::Splash, s.point, glm::vec3(s.area, s.mass, 0.0f), kUp, who, s.speed};
        RippleSplash(e);
        if (who >= 0 && who < static_cast<int>(splashedAt_.size())) {
            double&    last  = splashedAt_[static_cast<size_t>(who)];
            const bool again = time_ - last < 0.6;
            last             = time_;
            if (again) continue;
            e.b.y = 75.0f;
        }
        events_.push_back(e);
    }
    // People. In water too deep to stand in they swim (CharacterSwim.cpp: the water holds them up,
    // brakes a fall into it, and their strokes take them along, under and up). Here: the splash of
    // one going in, a fall's harm, and a fall into shallow water braked.
    constexpr float kBrake = 5.0f;  // 1/s: how fast the water takes the speed out of a fall into it (shallow water)
    feetWas_.resize(characters_.size(), -1e9f);
    dryFall_.resize(characters_.size());
    for (size_t i = 0; i < characters_.size(); ++i) {
        Character&      c    = *characters_[i];
        const BodyState st   = c.State();
        const bool      limp = st == BodyState::Ragdoll || st == BodyState::Dead;
        glm::vec3       feet = c.Position();
        if (limp) feet = c.GetRagdoll().BoneWorld(Ragdoll::Pelvis).pos - kUp * 0.95f;
        float      surface = 0.0f;
        const bool over    = !c.InVehicle() && water_->Surface(feet.x, feet.z, surface);
        const float depth  = over ? surface - feet.y : -1e9f;
        // The bottom under the feet, and whether one could stand on it with the head out.
        float floor = -1e9f;
        if (over) {
            RayHit g;
            if (physics_->Raycast(feet + kUp * 0.1f, feet - kUp * 60.0f, g, Layer::Static | Layer::Prop | Layer::Vehicle)) floor = g.point.y;
        }
        const bool deep = over && !limp && surface - floor > 1.6f;
        // Over deep water a fall ends in the water: no taking over by the body in the air, and only a
        // high one hurts (from about 10 m; 50 m kills). Back over ground, one's own settings again.
        DryFall& dry = dryFall_[i];
        if (deep && !dry.saved) {
            dry = {true, c.tuning.bodyFallHeight, c.tuning.fallHurtSpeed, c.tuning.fallDeathSpeed};
            c.tuning.bodyFallHeight = 1e3f;
            c.tuning.fallHurtSpeed  = std::max(dry.hurt, 14.0f);
            c.tuning.fallDeathSpeed = std::max(dry.death, 31.0f);
        } else if (!deep && dry.saved && (c.Mover().Grounded() || !over)) {
            c.tuning.bodyFallHeight = dry.height, c.tuning.fallHurtSpeed = dry.hurt, c.tuning.fallDeathSpeed = dry.death;
            dry.saved = false;
        }
        // Going in feet first: a splash as big as the fall was fast (a body falls in as a ragdoll
        // and splashes through its bones, above).
        if (over && !limp && feetWas_[i] < 0.0f && depth >= 0.0f) {
            // (The capsule falls by the game's gravity: the speed real gravity gives for the same drop.)
            const float fall = -c.Velocity().y * std::sqrt(std::abs(physics_->Gravity() / std::min(c.Mover().Config().gravity, -1.0f)));
            if (fall > 1.5f) {
                events_.push_back({SimEvent::Splash, glm::vec3(feet.x, surface, feet.z), glm::vec3(0.12f, 75.0f, 0.0f), kUp, static_cast<int>(i), fall});
                RippleSplash(events_.back());
                splashedAt_[i] = time_;
            }
        }
        feetWas_[i] = depth;
        // A fall into water too shallow to swim in: braked as the water brakes a body, on its way to
        // the bottom. (Deep water: the swimmer's own physics, CharacterSwim.cpp.)
        if (over && !limp && !deep && st != BodyState::Swim && depth > 0.0f && !c.Mover().Grounded() && c.Mover().VerticalSpeed() < 0.0f)
            // (the capsule's game speed braked over the same depth as the real speed would be)
            c.Mover().SetVerticalSpeed(std::min(0.0f, c.Mover().VerticalSpeed() * std::exp(-kBrake * std::sqrt(std::abs(c.Mover().Config().gravity / physics_->Gravity())) * dt) -
                                                          c.Mover().Config().gravity * dt));
    }
    // Cars: the engine breathes through an intake high in its bay; water there, and it is drowned
    // for good (water in the cylinders: it does not start again).
    carDrowned_.resize(cars_.size(), 0);
    for (size_t i = 0; i < cars_.size(); ++i) {
        Car&               car = *cars_[i];
        const VehicleSpec& s   = car.vehicle.Spec();
        if (!carDrowned_[i] && water_->Depth(car.vehicle.ToWorld({0.0f, s.size.y * 0.55f, 0.35f * s.size.z})) > 0.0f) {
            carDrowned_[i] = 1;
            Log("car", "drowned", static_cast<int>(i));
        }
        if (carDrowned_[i]) car.vehicle.SetEngine(false);
    }
    (void)dt;
}

void Simulation::Step(const PlayerControls& controls, float dt) {
    using Clock = std::chrono::steady_clock;
    const auto t0 = Clock::now();
    auto       ms = [](Clock::time_point a, Clock::time_point b) { return std::chrono::duration<float, std::milli>(b - a).count(); };
    events_.clear();
    time_ += dt;
    Character& player = Player();

    // What the camera follows, as things stand when it is asked.
    auto cameraTarget = [&] {
        CameraTarget ct;
        ct.feet        = player.Position();
        ct.aiming      = controls.aim && player.Equipped() != WeaponKind::None && player.TwoHandItem() < 0;
        ct.crouched    = player.Crouched();
        ct.sprinting   = controls.sprint && glm::length(Flatten(player.Velocity())) > 4.2f;
        ct.recoilPitch = player.RecoilPitch();
        ct.ignoreBody  = player.Mover().BodyId();
        ct.velocity    = player.Velocity();
        ct.grounded    = player.Mover().Grounded();
        if (player.InCover()) {
            const glm::vec3 t     = glm::cross(kUp, player.Cover().normal);
            const glm::vec3 stick = camera_.FlatRight() * controls.move.x + camera_.FlatForward() * controls.move.y;
            ct.inCover            = true;
            ct.coverOpen          = player.Cover().side == 1 ? t : -t;
            ct.coverMeant         = player.Cover().phase == CoverPhase::Peek || std::abs(glm::dot(stick, t)) > 0.3f;
        }
        if (player.State() == BodyState::Ragdoll || player.State() == BodyState::Dead) {
            ct.feet = player.GetRagdoll().BoneWorld(Ragdoll::Pelvis).pos - kUp * 0.9f;
        }
        if (Car* car = PlayerCar()) {
            // In a car the camera follows the car, not the person getting comfortable in it.
            Xform o          = car->vehicle.Origin();
            float in         = player.VehiclePhase() == CarPhase::Seated || player.VehiclePhase() == CarPhase::ShutIn ? 1.0f : 0.0f;
            ct.vehicle       = in > 0.0f;
            ct.vehicleYaw    = YawOfQuat(o.rot);
            ct.vehicleSpeed  = car->vehicle.Telemetry().speed;
            ct.vehicleLength = car->model->boundsMax.z - car->model->boundsMin.z;
            if (ct.vehicle) {
                ct.feet       = o.pos;
                ct.aiming     = false;
                ct.ignoreBody = car->vehicle.Body();
            }
        }
        return ct;
    };
    // In a car the camera is placed once the car has moved, below. Placed here it followed the car
    // where it had been a step before, v x dt behind the car that is drawn: when one frame took
    // longer than the one before, the car leapt ahead and the camera fell back (30 cm at 130 km/h
    // for a frame of 25 ms among frames of 17), and caught up in the next.
    // (LOCO_CAR_CAMERA_EARLY=1: the old order, to compare.)
    const char* early     = std::getenv("LOCO_CAR_CAMERA_EARLY");
    const bool  carCamera = cameraTarget().vehicle && !(early && early[0] == '1');
    if (!carCamera) camera_.Update(cameraTarget(), controls.lookYaw, controls.lookPitch, *physics_, dt);

    // What the crosshair is on: a ray from the camera, starting past the player.
    glm::vec3 dir  = camera_.Forward();
    glm::vec3 from = camera_.Position() + dir * (camera_.Distance() * 0.9f);
    aimPoint_      = camera_.Position() + dir * 90.0f;
    aimedCharacter_ = -1;
    {
        glm::vec3 start = from;
        RayHit    hit;
        for (int i = 0; i < 5; ++i) {
            if (!physics_->Raycast(start, aimPoint_, hit, kBulletMask)) break;
            if (hit.tag.kind == BodyKind::RagdollBone && hit.tag.owner == 0) {
                start = hit.point + dir * 0.06f;
                continue;
            }
            aimPoint_ = hit.point;
            if (hit.tag.kind == BodyKind::RagdollBone) aimedCharacter_ = hit.tag.owner;
            break;
        }
    }

    CharacterInput in;
    glm::vec3      move = camera_.FlatForward() * controls.move.y + camera_.FlatRight() * controls.move.x;
    if (glm::length(move) > 1.0f) move = glm::normalize(move);
    in.move      = move;
    in.sprint    = controls.sprint;
    in.walk      = controls.walk;
    in.crouch    = controls.crouch;
    in.aim       = controls.aim;
    in.faceView  = controls.faceView;
    in.blindFire = controls.blindFire;
    in.fire      = controls.fire;
    // The aim button let go of: the weapon comes down now. (Shots fired while aiming keep it up a
    // moment after the last of them only for someone who goes on holding it, or who fires from the
    // hip without aiming.)
    in.dropAim   = playerAimed_ && !controls.aim;
    playerAimed_ = controls.aim;
    in.jump      = controls.jump;
    in.swimUp    = controls.swimUp;
    in.swimDown  = controls.swimDown;
    in.interact  = controls.interact;
    // A handle or a button in reach takes the interact key before a prop does (unless the prop
    // is nearer); with neither, a drink in the hand is sipped.
    {
        // What is looked at: within 12% of the picture's height of the crosshair.
        player.SetView(camera_.Position(), dir, 0.24f * std::tan(Radians(camera_.Fov()) * 0.5f));
        const glm::vec3 chest = player.Position() + kUp * 1.2f, facing = DirFromYaw(player.Yaw());
        fixtureCandidate_     = -1;
        float nearest         = 1e9f;
        if (!player.InVehicle() && player.State() == BodyState::Locomotion) {
            for (int f = 0; f < static_cast<int>(fixtures_.size()); ++f) {
                const glm::vec3 handle = FixtureHandle(f);
                const float     d      = glm::distance(chest, handle);
                const glm::vec3 flat   = Flatten(handle - player.Position());
                if (d > level_.fixtures[static_cast<size_t>(f)].reach || (glm::length(flat) > 0.3f && glm::dot(glm::normalize(flat), facing) < 0.1f)) continue;
                // A dispenser with what it made still standing on it: that is taken first.
                if (level_.fixtures[static_cast<size_t>(f)].kind == FixtureKind::Dispenser) {
                    const glm::vec3 tray  = level_.fixtures[static_cast<size_t>(f)].pose.Apply(level_.fixtures[static_cast<size_t>(f)].givesAt);
                    bool            taken = true;
                    for (const Prop& p : props_) {
                        if (p.heldBy < 0 && !p.inBag && p.body >= 0 && glm::distance(physics_->GetPose(p.body).pos, tray) < 0.12f) taken = false;
                    }
                    if (!taken) continue;
                }
                // (A handle the crosshair is on comes before one that is merely nearer.)
                const float off   = player.OffCrosshair(handle);
                const float score = off <= player.CrosshairRadius() ? -10.0f + off : d;
                if (score < nearest) nearest = score, fixtureCandidate_ = f;
            }
        }
        // A boot lid being shut by hand: let go of once it is down, where it latches.
        for (auto& car : cars_) {
            const int lid = car->TrunkPart();
            if (lid < 0) continue;
            const LivePart& lp = car->body.Parts()[static_cast<size_t>(lid)];
            if (lp.driven && lp.target == 0.0f && lp.angle < 0.03f) car->body.Release(lid);
        }
        // A boot stood at, facing the car, the car standing still.
        trunkCandidate_ = -1;
        if (fixtureCandidate_ < 0 && !player.InVehicle() && player.State() == BodyState::Locomotion) {
            float best = 0.9f;
            for (int k = 0; k < static_cast<int>(cars_.size()); ++k) {
                const Car& car = *cars_[static_cast<size_t>(k)];
                if (!car.model || glm::length(car.vehicle.Velocity()) > 0.8f || car.vehicle.Telemetry().upsideDown) continue;
                const glm::vec3 to = Flatten(car.TrunkStand() - player.Position());
                const glm::vec3 in = Flatten(car.vehicle.Origin().rot * kFwd);
                if (glm::length(to) < best && glm::dot(facing, in) > 0.3f) best = glm::length(to), trunkCandidate_ = k;
            }
        }
        if (controls.interact && trunkCandidate_ >= 0 && player.PickupCandidate() < 0 && UseTrunk(trunkCandidate_)) in.interact = false;
        const int prop = player.PickupCandidate();
        if (fixtureCandidate_ >= 0 && prop >= 0) {
            // Between a handle and a thing to pick up: the one looked at; neither looked at, the nearer.
            const glm::vec3 at      = physics_->GetPose(props_[static_cast<size_t>(prop)].body).pos;
            const float     propOff = player.OffCrosshair(at);
            const float     propScore = propOff <= player.CrosshairRadius() ? -10.0f + propOff : glm::distance(chest, at) + 0.15f;
            if (propScore < nearest) fixtureCandidate_ = -1;
        }
        if (controls.interact && fixtureCandidate_ >= 0) {
            if (player.StartTouch(FixtureHandle(fixtureCandidate_))) touching_ = fixtureCandidate_;
            in.interact = false;
        } else if (controls.interact && prop < 0 && player.DrinkInHand() >= 0) {
            player.StartSip();
            in.interact = false;
        }
        if (touching_ >= 0 && player.TookTouch()) {
            UseFixture(touching_);
            touching_ = -1;
        } else if (touching_ >= 0 && !player.Touching()) {
            touching_ = -1;  // the reach was cut short
        }
    }
    in.drop      = controls.drop;
    in.throwItem = controls.throwItem;
    in.cover     = controls.cover;
    in.reload    = controls.reload;
    in.equip     = controls.equip;
    if (controls.pickWeapon >= 0 && controls.pickWeapon < static_cast<int>(WeaponModel::Count)) SelectWeapon(player, static_cast<WeaponModel>(controls.pickWeapon));
    if (controls.gunLoad >= 0) SetPropGunLoad(controls.gunLoad);
    in.vehicle   = controls.vehicle;
    in.aimDir    = dir;
    in.aimPoint  = aimPoint_;
    pickCandidate_ = player.PickupCandidate();
    if (pickCandidate_ >= 0) {
        in.hasLookPoint = true;
        in.lookPoint    = physics_->GetPose(props_[pickCandidate_].body).pos;
    } else {
        // Glance at people nearby.
        float best = 5.0f;
        for (size_t i = 1; i < characters_.size(); ++i) {
            glm::vec3 d = characters_[i]->HeadWorld() - player.HeadWorld();
            if (glm::length(d) < best && glm::dot(Flatten(d), player.Forward()) > 0.0f) {
                best            = glm::length(d);
                in.hasLookPoint = true;
                in.lookPoint    = characters_[i]->HeadWorld();
            }
        }
    }
    if (controls.ragdoll) player.ForceRagdoll(-player.Forward() * 150.0f + kUp * 40.0f);
    WaterInput(player, in);
    const auto t1 = Clock::now();
    player.Update(in, dt);
    const auto t2 = Clock::now();
    times_.npcMax = 0.0f, times_.npcSlowest = -1;
    Reinforce(dt);
    if (police_) police_->Update(dt);
    for (size_t i = 0; i + 1 < characters_.size(); ++i) {
        const auto a = Clock::now();
        CharacterInput npc = NpcInput(static_cast<int>(i), dt);
        WaterInput(*characters_[i + 1], npc);
        characters_[i + 1]->Update(npc, dt);
        const float t = ms(a, Clock::now());
        if (t > times_.npcMax) times_.npcMax = t, times_.npcSlowest = static_cast<int>(i + 1);
    }
    const auto t3 = Clock::now();

    // Whoever is at a wheel drives. The stick is in camera space on foot; in a car it is the
    // pedals and the wheel.
    if (player.Driving()) {
        DriveInput d;
        d.forward   = controls.throttle > 0.0f ? controls.throttle : std::max(controls.move.y, 0.0f);
        d.backward  = controls.brake > 0.0f ? controls.brake : std::max(-controls.move.y, 0.0f);
        d.steer     = controls.steer != 0.0f ? controls.steer : -controls.move.x;
        d.handbrake = controls.handbrake ? 1.0f : 0.0f;
        cars_[static_cast<size_t>(player.CarIndex())]->vehicle.SetInput(d);
    }
    for (auto& c : cars_) c->Update(dt, time_);

    for (size_t i = 0; i < props_.size(); ++i) {
        propPrevVel_[i]     = physics_->LinearVelocity(props_[i].body);
        propHitCooldown_[i] = std::max(0.0f, propHitCooldown_[i] - dt);
    }
    KeepGround();
    const auto t4 = Clock::now();
    physics_->Step(dt);
    UpdateWater(dt);
    UpdateRipples(dt);
    UpdateDebris(dt);
    Breaks().Update(dt, *physics_);
    UpdateGrenades(dt);
    const auto t5 = Clock::now();
    // The cars have moved: whoever rides in one moves with it, not a tick behind.
    for (auto& c : characters_) c->FollowCar();
    // In a car the camera is placed now the car has moved, and it follows the car by the time the
    // car moved by: the physics moves it in whole steps of 1/240 s, 4 in one frame of 17 ms and 5 in
    // the next; followed by the frame's own length, the camera fell back from the car and caught up
    // by 5 to 7 cm, frame after frame.
    if (carCamera) {
        CameraTarget ct  = cameraTarget();
        ct.vehicleMoved  = physics_->Stepped();
        camera_.Update(ct, controls.lookYaw, controls.lookPitch, *physics_, dt);
    }
    if (!cars_.empty()) {
        std::vector<Car*> list;
        for (auto& c : cars_) list.push_back(c.get());
        DispatchCarImpacts(*physics_, list.data(), static_cast<int>(list.size()), time_);
        for (size_t i = 0; i < cars_.size(); ++i) {
            const auto& crashes = cars_[i]->crashes;
            if (!crashes.empty() && crashes.back().time >= time_ - 1e-6) {
                const CrashRecord& cr = crashes.back();
                events_.push_back({SimEvent::Crash, cars_[i]->vehicle.ToWorld(cr.point), glm::vec3(0.0f), kUp, static_cast<int>(i), cr.speed});
                // The people inside feel it too.
                float hurt = std::max(0.0f, cr.speed - 9.0f) * 0.5f;
                for (int seat = 0; seat < cars_[i]->SeatCount() && hurt > 0.0f; ++seat) {
                    int who = cars_[i]->occupant[seat];
                    if (who < 0) continue;
                    HitInfo h;
                    h.damage = hurt;
                    h.dir    = -(cars_[i]->vehicle.Origin().rot * kFwd);
                    characters_[static_cast<size_t>(who)]->OnHit(h);
                }
            }
        }
        ProcessRunOver(dt);
    }
    // An object landing on a limb can launch it; keep ragdolls within what a body can do.
    for (auto& c : characters_) c->GetRagdoll().ClampSpeeds(14.0f, 22.0f);
    ProcessContacts();
    ProcessFlying(dt);

    // A thrown or dropped prop collides with characters again once it has left the hand, and only
    // once it is clear of that body: a bag dropped on the back lay against the capsule and, let
    // collide with it, pushed the one who dropped it over.
    for (auto& p : props_) {
        if (p.noCollideTimer > 0.0f) {
            p.noCollideTimer -= dt;
            bool clear = true;
            if (p.noCollideTimer <= 0.0f && p.ignoreBody >= 0) {
                clear = physics_->Overlap(p.body, p.ignoreBody, 0.02f) < -0.01f;
                for (int b : p.ignoreMore) clear = clear && physics_->Overlap(p.body, b, 0.02f) < -0.01f;
                if (!clear) p.noCollideTimer = 0.1f;  // looked at again in a moment
            }
            if (p.noCollideTimer <= 0.0f && p.ignoreBody >= 0 && clear) {
                physics_->IgnorePair(p.body, p.ignoreBody, false);
                p.ignoreBody = -1;
                for (int b : p.ignoreMore) physics_->IgnorePair(p.body, b, false);
                p.ignoreMore.clear();
            }
        }
    }
    // A bag taken off is out of its wearer's way until it is clear of the body (Props.h: asideOf).
    for (auto& p : props_) {
        if (p.asideOf < 0) continue;
        if (p.heldBy >= 0 || p.asideOf >= static_cast<int>(characters_.size())) {
            p.asideOf = -1;  // taken again: its layer is the hand's now
            continue;
        }
        const Character& c     = *characters_[static_cast<size_t>(p.asideOf)];
        bool             clear = physics_->Overlap(p.body, c.Mover().BodyId(), 0.05f) < -0.03f;
        for (const auto& part : c.GetRagdoll().Parts()) {
            if (clear && part.body >= 0) clear = physics_->Overlap(p.body, part.body, 0.05f) < -0.03f;
        }
        if (!clear) continue;
        physics_->SetLayer(p.body, Layer::Prop, kPropCollisionMask);
        p.asideOf = -1;
    }
    // Soft bags not worn: laid where their physics body is, the strap falling onto them.
    for (auto& p : props_) {
        if (!p.soft || p.heldBy >= 0 || p.inBag) continue;
        const Xform pose = physics_->GetPose(p.body);
        float       low  = 1e9f;
        for (const glm::vec3& h : {glm::vec3(-1, -1, -1), glm::vec3(1, -1, -1), glm::vec3(-1, 1, -1), glm::vec3(1, 1, -1), glm::vec3(-1, -1, 1), glm::vec3(1, -1, 1),
                                   glm::vec3(-1, 1, 1), glm::vec3(1, 1, 1)})
            low = std::min(low, pose.Apply(h * p.def.shape.half).y);
        p.soft->Lie(dt, pose, low);
    }
    UpdateFixtures(dt);
    UsePortals();
    mission_.Update(*this);
    if (audit) audit->Sample(*this, dt);
    const auto t6  = Clock::now();
    times_.camera  = ms(t0, t1);
    times_.player  = ms(t1, t2);
    times_.npcs    = ms(t2, t3);
    times_.cars    = ms(t3, t4);
    times_.physics = ms(t4, t5);
    times_.after   = ms(t5, t6);
    times_.total   = ms(t0, t6);
}

// A moving car and a person on foot: the capsule is kinematic and would stop a car dead, so cars
// do not collide with it. Being hit is decided here, and then the rag doll, which the car does
// collide with, takes over.
void Simulation::ProcessRunOver(float dt) {
    (void)dt;
    for (auto& carPtr : cars_) {
        Car&      car = *carPtr;
        glm::vec3 v   = car.vehicle.Velocity();
        if (glm::length(v) < 1.3f) continue;
        const glm::vec3 lo = car.model->boundsMin, hi = car.model->boundsMax;
        for (auto& chPtr : characters_) {
            Character& ch = *chPtr;
            if (ch.InVehicle() || ch.State() == BodyState::Ragdoll || ch.State() == BodyState::Dead) continue;
            const float r = 0.30f;
            glm::vec3   p = car.vehicle.ToCar(ch.Position() + kUp * 0.9f);
            // Mirrors do not knock people over: use the body's width.
            float halfW = std::min(hi.x, std::abs(car.model->wheelCentre[0].x) + 0.18f);
            if (std::abs(p.x) > halfW + r || p.z < lo.z - r || p.z > hi.z + r || p.y < -0.3f || p.y > hi.y + 0.9f) continue;
            glm::vec3 at      = ch.Position() + kUp * 0.9f;
            glm::vec3 pointV  = car.vehicle.PointVelocity(at);
            glm::vec3 rel     = pointV - ch.Velocity();
            glm::vec3 away    = SafeNormalize(Flatten(at - car.vehicle.BodyPose().pos), kFwd);
            float     closing = glm::dot(rel, away);
            if (closing < 1.0f) continue;
            const float mass = 75.0f;
            ch.SetHealth(ch.Health() - std::max(0.0f, closing - 3.0f) * 9.0f);
            // Low cars scoop people onto the bonnet, tall ones knock them down the road.
            float lift = Saturate(1.3f - (hi.y - 0.4f)) * 0.5f + 0.25f;
            ch.ForceRagdoll((Flatten(pointV) * 0.75f + kUp * (std::min(closing, 9.0f) * lift)) * mass);
            physics_->ApplyImpulse(car.vehicle.Body(), -SafeNormalize(v, kFwd) * (mass * closing * 0.45f), at);
            events_.push_back({SimEvent::Hit, at, at, SafeNormalize(v, kFwd), ch.Id(), closing});
            if (ch.Id() > 0 && ch.Id() - 1 < static_cast<int>(brains_.size())) brains_[static_cast<size_t>(ch.Id() - 1)].alarm = 6.0f;
        }
    }
}

}  // namespace loco
