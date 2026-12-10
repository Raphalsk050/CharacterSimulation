#pragma once
/**
 * Simulation - The whole game state, steppable without a window.
 *
 * Owns the physics world, the level, the props, the player, the NPCs and the camera. The app
 * feeds it PlayerControls and draws what it exposes; the e2e tests feed it scripted controls and
 * read the metrics. Same code path either way.
 */

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "camera/ThirdPersonCamera.h"
#include "character/Character.h"
#include "sim/ClimbSurvey.h"
#include "sim/Mission.h"
#include "vehicle/Car.h"
#include "sim/Mind.h"
#include "physics/Water.h"
#include "physics/WaterRipples.h"
#include "physics/WaterSpray.h"
#include "world/Islands.h"
#include "world/Level.h"

#include "sim/Police.h"

namespace se {
struct SkinnedModelData;
}

namespace loco {

class MotionAudit;

struct PlayerControls {
    glm::vec2 move{0.0f};               // x: right, y: forward (camera relative), length 0..1
    float     lookYaw = 0.0f, lookPitch = 0.0f;  // radians this tick (yaw > 0 turns left)
    bool      sprint = false, walk = false, crouch = false, aim = false, fire = false;
    bool      jump = false, interact = false, drop = false, throwItem = false, reload = false;  // edges
    bool      cover = false;  // edge: into cover at the wall or low obstacle in reach, out of it again
    bool      blindFire = false;  // aimed crouched behind low cover: the weapon alone over it (CharacterInput::blindFire)
    int       equip = -1;
    int       pickWeapon = -1;  // the weapon menu: a WeaponModel to take out (0 = None: put it away), -1 none (edge)
    int       gunLoad    = -1;  // the test gun: which of PropLibrary::GunLoads to fire from now on, -1 keep (edge)
    bool      ragdoll = false;  // debug: knock the player over
    // Swimming (held): up towards the surface, down under it (from the surface: a dive).
    bool      swimUp = false, swimDown = false;
    // A torch held up: standing, the body comes round after the view (CharacterInput::faceView).
    bool      faceView = false;
    // Cars. `vehicle` is the get in / get out key. At the wheel, `move` drives (forward = gas,
    // back = brake then reverse, sideways = steer) unless these are given.
    bool  vehicle  = false;  // edge
    float throttle = 0.0f, brake = 0.0f, steer = 0.0f;  // 0..1, 0..1, -1..1 (positive left)
    bool  handbrake = false;
};

// The player's gait from a run button: walking unless it is held. Held, the body sprints; let go
// while still moving, it keeps a jog; only stopping (the stick or the keys let go for a moment)
// brings it back to a walk. `Update` fills `walk` / `sprint` of the controls.
struct GaitLatch {
    enum class Gear { Walk, Jog, Sprint };
    Gear  gear  = Gear::Walk;
    float still = 0.0f;  // s with no move input
    // Let go this long, the player has stopped: a key change from W to A leaves a frame or two
    // with nothing pressed, which is not stopping.
    static constexpr float kStopTime = 0.2f;
    void Update(PlayerControls& c, bool runHeld, float dt) {
        const bool moving = glm::length(c.move) > 0.15f;
        still             = moving ? 0.0f : still + dt;
        if (still >= kStopTime) gear = Gear::Walk;
        if (runHeld && moving) gear = Gear::Sprint;
        else if (gear == Gear::Sprint) gear = Gear::Jog;
        c.sprint = gear == Gear::Sprint;
        c.walk   = gear == Gear::Walk;
    }
};

struct SimEvent {
    // Splash: a = where it went into the water (on the surface), value = m/s it went in at,
    // b = (m^2 of it that hit the surface, its kg, 1 for a bullet), character = who (-1: a thing).
    enum Type { Shot, Impact, Hit, Thump, Crash, Explosion, Bounce, Splash, Pass, Punch } type = Shot;  // Bounce: a grenade not yet armed coming off something; value = m/s it met it at  // Explosion: a = where, value = its radius  // Crash: value = m/s the hit took out of the car, character = car index
    // Hit: a = where the bullet went in; b = where it came out of the body (a itself: it stayed in);
    // normal = the way it was going; value = the damage.
    // Punch: a = where the fist met the head's hitbox, normal = the way the fist was going,
    // character = who was punched, value = the impulse, side = the punch (0..2), matter = who punched.
    glm::vec3 a{0.0f}, b{0.0f}, normal{0.0f, 1.0f, 0.0f};
    int       character = -1;
    float     value     = 0.0f;
    // Pass: a round went on through what it struck (world/Ballistics.h): a = where it came out,
    // b = where this leg of its way ends, normal = its way now, value = the share of its energy left.
    // Impact and Pass: what was struck (Matter: 0 hard, 1 glass, 2 wood, 3 steel, 4 soft; -1 not known);
    // side 1: the far face, where a round came out.
    int       matter = -1, side = 0;
};

// A grenade on its way: a point that flies in an arc, bounces while it is not armed and bursts
// where it lands once it is, or when its fuse runs out.
struct Grenade {
    int       serial = 0, shooter = -1;
    glm::vec3 pos{0.0f}, vel{0.0f};
    float     age = 0.0f, flown = 0.0f;
    bool      dud = false;  // it met something before it was armed: only its fuse sets it off now
    WeaponDef weapon;
};
// A burst that has just happened, for whoever draws it (kept for kBlastShown seconds).
struct Blast {
    int       serial = 0;
    glm::vec3 pos{0.0f};
    float     radius = 0.0f, age = 0.0f;
};
inline constexpr float kBlastShown = 2.2f;

struct NpcBrain {
    NpcBehaviour           behaviour = NpcBehaviour::Idle;
    std::vector<glm::vec3> waypoints;
    int                    next  = 0;
    float                  wait  = 0.0f, alarm = 0.0f;
    // Who it is, how it is, and what it has noticed (sim/Mind.h; SimOptions::npcsReact).
    Persona                who;
    Mood                   how;
    float                  aimedFor = 0.0f, fleeFor = 0.0f, dodgeFor = 0.0f, dodgeIn = 0.0f;
    glm::vec3              dodgeDir{0.0f};
    bool                   fleeing = false;
    int                    fled = 0, dodges = 0, cowered = 0, stood = 0;
    glm::vec3              home{0.0f};
    float                  homeYaw = 0.0f;
    glm::vec3              tint{0.6f};
};

// A case or a magazine lying about (a physics body on the level, for a while).
struct Debris {
    int         serial = 0;
    int         body   = -1;
    WeaponModel model  = WeaponModel::None;
    bool        casing = false;
    glm::vec3   half{0.01f};   // the body's box
    Xform       meshInBody;    // a magazine's meshes are in its weapon's frame: that frame in the body's
    float       age = 0.0f, life = 4.0f;
};

// Milliseconds the last Step spent in each part (for the perf sweep and the debug panel).
struct SimTimes {
    float camera = 0.0f, player = 0.0f, npcs = 0.0f, cars = 0.0f, physics = 0.0f, after = 0.0f, total = 0.0f;
    float npcMax = 0.0f;  // the slowest single NPC
    int   npcSlowest = -1;
};

class Breakables;  // world/Breakables.h

struct SimOptions {
    // Relative to the assets folder. The new pack (animacoes_fbx) over the Epic set since
    // 2026-12-05; before, animsets/uefn.json (and before that animsets/ual.json).
    std::string animset = "animsets/novo.json";
    bool        flatLevel = false;
    bool        spawnNpcs = true;
    bool        spawnProps = true;
    bool        spawnCars  = true;
    bool        vehicleLevel = false;  // the proving ground alone, without the gym
    std::string level;                 // "city": the city; "police": the police yard (Level.h); empty: the test level
    // The player's CharacterTuning::bulletShock: 0, a round takes them off their animation as it
    // does anyone; the game itself asks for more (GameLayer), so that being shot at can be played.
    float       playerBulletShock = 0.0f;
    // ... and everyone else's (officers, people in the street).
    float       npcBulletShock = 0.0f;
    // The people who are not officers notice a weapon on them, shots near them and a car coming
    // at them, and do something about it, each by who it is (the game: yes; a test that stands
    // someone down a range to be aimed at: no).
    bool        npcsReact = false;
    // The police yard: officers kept on their feet. While fewer stand, one more comes in every
    // few seconds, by a way in the player cannot see (the game: 6; 0: none come, and a test's
    // fight stays as it was set up).
    int         policeKeep = 0;
    // Called by Init (on its own thread) once the level is laid out, while the animations are
    // still loading: from then on GetLevel's plants, ground cover, islands, sun, zones and player
    // spawn stay as they are (its boxes do not: the climbable edges' marks are added at the end
    // of Init).
    std::function<void()> levelReady;
    // Rounds go through glass, boards, sheet metal and cars' sides (world/Ballistics.h); false: every
    // round stops at the first thing it meets, as before. LOCO_PENETRATION=0 turns it off.
    bool        bulletsGoThrough = true;
};

class Simulation : public ICharacterHost {
   public:
    Simulation();  // (out of line: Breakables is only declared here)
    ~Simulation() override;
    bool Init(const SimOptions& options, std::string* error = nullptr);
    const SimOptions& Options() const { return options_; }  // as last given to Init
    void Shutdown();
    void Reset();  // back to the spawn state without reloading assets

    void Step(const PlayerControls& controls, float dt);

    // ICharacterHost
    PhysicsWorld&      Physics() override { return *physics_; }
    std::vector<Prop>& Props() override { return props_; }
    void               Fire(const BulletShot& shot) override;
    void               Launch(const BulletShot& shot) override;
    MeleeResult        Strike(const MeleeStrike& strike) override;
    // Something bursts at `at`: every body, loose thing and car within `radius` it can see is hurt
    // and thrown, by `damage` and `impulse` (N s on a person) at the middle, less towards the edge.
    void               Explode(const glm::vec3& at, float radius, float damage, float impulse, int shooter);
    const std::vector<Grenade>& Grenades() const { return grenades_; }
    const std::vector<Blast>&   Blasts() const { return blasts_; }
    void               Drop(const WeaponDrop& drop) override;
    // The test gun (WeaponModel::PropGun): which of PropLibrary::GunLoads it fires, and the props
    // its rounds made, oldest first. Past kMaxFired the oldest one not in a hand is taken back for
    // the next round (props are never erased: their indices are held elsewhere).
    static constexpr int    kMaxFired = 24;
    int                     PropGunLoad() const { return propGunLoad_; }
    void                    SetPropGunLoad(int load);  // wraps round both ways
    const std::vector<int>& FiredProps() const { return firedProps_; }
    const std::vector<Debris>& DebrisList() const { return debris_; }
    // The level's panes, boards and panels, broken where they were struck (world/Breakables.h).
    Breakables&        Breaks();
    // Puts this weapon in the character's hand for its kind (the one of that kind it had goes),
    // magazine full and its spare rounds with it. Returns the prop.
    int                GiveWeapon(Character& c, WeaponModel model, bool equip = true);
    // The officers after the player (sim/Police.h); null where the level has none and none was added.
    PoliceSquad*       Police() { return police_.get(); }
    // One more officer, armed, put down there (the squad is made if there is none yet).
    int                AddPolice(const glm::vec3& pos, float yaw, WeaponModel weapon);
    // Officers brought in to keep the yard's numbers up (SimOptions::policeKeep); of them, how
    // many came in a body a fallen one had left; and the character the last one came in.
    int                Reinforced() const { return reinforced_; }
    int                ReusedBodies() const { return reusedBodies_; }
    int                LastReinforcement() const { return lastReinforcement_; }
    // The weapon menu: takes this model out (None puts the weapon in hand away). Each model keeps
    // its rounds while it is put away, so taking it out again finds it as it was left. Refused
    // (false) while the body cannot act: in the air, down, at the wheel, carrying with two hands.
    bool               SelectWeapon(Character& c, WeaponModel model);
    // Rounds a model has for this character: in hand or as it was put away; -1 if never taken out.
    int                RoundsOf(const Character& c, WeaponModel model, int* reserve = nullptr) const;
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
    // Data-driven scene physics management (also used by MapLiveEdit for live transforms/spawns).
    int                                            BuildSceneInstanceBody(size_t index);
    void                                           RemoveSceneInstanceBody(size_t index);
    bool                                           UpdateSceneInstanceTransform(const std::string& guid, const glm::vec3& pos, const glm::quat& rot, const glm::vec3& scale);
    bool                                           ReloadSceneFromDisk(std::string* error = nullptr);
    // Every edge of the level that can be climbed, mantled or vaulted (sim/ClimbSurvey.h); each is
    // marked on the level with a band.
    const std::vector<ClimbEdge>&                  ClimbEdges() const { return climbEdges_; }
    const Skeleton&                                Skel() const { return skeleton_; }
    AnimSet&                                       Anims() { return anims_; }
    std::shared_ptr<se::SkinnedModelData>          ModelData() const { return model_; }
    const std::string&                             ModelPath() const { return modelPath_; }
    // The character models that wear this set's animations as they are: every .glb in a folder of
    // assets/packs whose skeleton is this one bone for bone (names, parents, rest pose, and the same
    // way from the file to the character). The set's own model first. Read the first time asked.
    const std::vector<std::string>&                CharacterModels();
    const std::vector<SimEvent>&                   Events() const { return events_; }  // from the last Step
    const glm::vec3&                               AimPoint() const { return aimPoint_; }
    // The character whose body the crosshair is on (its index; -1: none), dead or alive.
    int                                            AimedCharacter() const { return aimedCharacter_; }
    double                                         Time() const { return time_; }
    int                                            AddProp(const PropDef& def, const Xform& pose);
    // Throws a new prop from `from` so that it arrives at `target` at `speed` m/s (the drop under
    // gravity on the way is allowed for). Returns the prop.
    int                                            Launch(const PropDef& def, const glm::vec3& from, const glm::vec3& target, float speed);
    int                                            SpawnNpc(const NpcSpawn& spawn);
    // An NPC on its feet again where its body lies, made anew as it was made (who it is, how it
    // goes about, its colour, immortal or not), facing the way it faced. False: not an NPC.
    bool                                           ReviveNpc(int id);
    // NPCs noticing a weapon on them, shots and cars, and running off scared (SimOptions::npcsReact).
    bool                                           NpcsReact() const { return options_.npcsReact; }
    void                                           SetNpcsReact(bool on);
    void                                           TeleportPlayer(const glm::vec3& feet, float yaw);
    // The archipelago's ground (world/Islands.h): tiles of its height map in the physics near the
    // player, the cars and `extra`. Nothing on a level without a height map.
    void                                           KeepGround(const std::vector<glm::vec3>& extra = {});
    const IslandGround&                            Ground() const { return ground_; }
    // The level's water (null where it has none): what a body feels in it (physics/Water.h).
    const Water*                                   GetWater() const { return water_.get(); }
    Water*                                         GetWater() { return water_.get(); }
    // The ripples and the foam on the water round the eye (null where there is no water): wakes,
    // rings, splashes (physics/WaterRipples.h). They follow the camera, or the point the game sets
    // (the eye it draws from), and are stepped with the rest.
    const WaterRipples*                            Ripples() const { return ripples_.get(); }
    WaterRipples*                                  Ripples() { return ripples_.get(); }
    // The water thrown up into the air by splashes, rounds and legs running through it
    // (physics/WaterSpray.h); null where there is no water.
    const WaterSpray*                              Spray() const { return spray_.get(); }
    WaterSpray*                                    Spray() { return spray_.get(); }
    void                                           SetRippleFocus(const glm::vec3& p) { rippleFocus_ = p, rippleFocusSet_ = true; }
    // m of water over a point (below 0: above the surface; -1e9 where there is none).
    float                                          WaterDepth(const glm::vec3& p) const { return water_ ? water_->Depth(p) : -1e9f; }
    // The surface over a point and the bottom under it (the level's ground, a deck, a car's roof;
    // not what floats): for a character, whether it swims there (ICharacterHost).
    bool                                           WaterAt(const glm::vec3& from, float& surface, float& bottom) override;
    // A car's engine drowned: water came in through its air intake (it will not start again).
    bool                                           CarDrowned(int car) const { return car >= 0 && car < static_cast<int>(carDrowned_.size()) && carDrowned_[static_cast<size_t>(car)]; }
    bool                                           TeleportPlayerTo(const std::string& marker);
    int                                            PickedProp() const { return pickCandidate_; }  // what "interact" would take
    // Trips through the pads since the last Reset, and the name of the last pad used.
    int                                            PortalTrips() const { return portalTrips_; }
    const std::string&                             LastPortal() const { return lastPortal_; }
    // The player stood on a pad to another level: "level:<name>" (empty: no). For whoever runs the
    // game to act on; the simulation itself goes on where it is.
    const std::string&                             LevelAsked() const { return levelAsked_; }

    // --- Things to interact with ---------------------------------------------------------------
    // Fixtures (Level.h): how far each is open (a door, 0..1) or how long it still works (a dispenser).
    struct Fixture {
        float            open = 0.0f, target = 0.0f;
        bool             working = false;
        float            timer   = 0.0f;
        int              made    = 0;
        std::vector<int> bodies;  // one for each part (-1: a part that is not solid)
    };
    const std::vector<Fixture>& Fixtures() const { return fixtures_; }
    Xform                       FixturePartPose(int fixture, int part) const;  // in the world, as it is now
    glm::vec3                   FixtureHandle(int fixture) const;
    int                         FixtureCandidate() const { return fixtureCandidate_; }  // what "interact" would work, or -1
    // The boot the player stands at (a car's index, -1 none) and what the interact key would do
    // there: "open boot", "put <thing> in the boot", "take <thing> out", "shut boot", "boot full".
    int                         TrunkCandidate() const { return trunkCandidate_; }
    std::string                 TrunkPrompt() const;
    // The interact key at that boot. False: nothing was done.
    bool                        UseTrunk(int car);
    // Works a fixture as a touch of its handle does: a door opens or closes, a dispenser starts.
    bool                        UseFixture(int fixture);
    int                         FindFixture(const std::string& name) const;
    // What the interact key would do now, in words ("Open fridge", "Pick up mug", "Drink"); empty: nothing.
    std::string                 InteractPrompt() const;
    // The journal: what happened since the last Reset that a mission may ask about. `what` is
    // "opened", "closed", "started", "made", "took", "wore", "looted", "dropped_bag", "drank", "pad".
    struct JournalEntry {
        std::string what, name;
        double      time  = 0.0;
        int         value = 0;
    };
    const std::vector<JournalEntry>& Journal() const { return journal_; }
    int                              Happened(const std::string& what, const std::string& name = "") const;  // how many times
    void                             Note(int character, const char* what, int prop) override;
    Mission&                         CurrentMission() { return mission_; }
    const Mission&                   CurrentMission() const { return mission_; }
    const SimTimes&                                Times() const { return times_; }

    // When set, every Step is handed to it (see sim/MotionAudit.h).
    MotionAudit* audit = nullptr;

   private:
    CharacterInput NpcInput(int index, float dt);
    // Makes the character `id` from a spawn: a new one at the end of the list (id == its size), or
    // anew in the place of the one there.
    int            MakeNpc(int id, const NpcSpawn& spawn);
    void           Reinforce(float dt);
    bool           playerAimed_ = false;  // the aim button was held last tick
    float          reinforceIn_ = 0.0f;
    int            reinforced_ = 0, reusedBodies_ = 0, lastReinforcement_ = -1;
    void           ProcessContacts();
    void ProcessFlying(float dt);
    void ProcessRunOver(float dt);
    void UsePortals();
    int         portalTrips_ = 0;
    std::string lastPortal_, levelAsked_;
    void                      BuildFixtures();
    void                      UpdateFixtures(float dt);
    void                      Log(const std::string& what, const std::string& name, int value = 0);
    std::vector<Fixture>      fixtures_;
    std::vector<JournalEntry> journal_;
    int                       fixtureCandidate_ = -1, touching_ = -1;
    Mission                   mission_;

    SimOptions                              options_;
    std::unique_ptr<PhysicsWorld>           physics_;
    std::unique_ptr<Water>                  water_;  // (after physics_: it goes first)
    std::unique_ptr<WaterRipples>           ripples_;
    std::unique_ptr<WaterSpray>             spray_;
    std::vector<std::vector<glm::vec3>>     rippleBones_;  // each person's bones as of the last step (their speed through the surface)
    glm::vec3                               rippleFocus_{0.0f};
    bool                                    rippleFocusSet_ = false;
    Level                                   level_;
    IslandGround                            ground_;
    // People in water (they swim by themselves: CharacterSwim.cpp): how deep each one's feet were
    // (for the splash going in); drowned engines.
    std::vector<float>                      feetWas_;
    std::vector<double>                     splashedAt_;  // when each person last went into the water (a body's bones: one splash)
    // Over water too deep to stand in, a fall is the water's to brake, not the body's to land: each
    // one's own fall settings, kept while they are swapped for the water's.
    struct DryFall {
        bool  saved = false;
        float height = 0.0f, hurt = 0.0f, death = 0.0f;
    };
    std::vector<DryFall>                    dryFall_;
    std::vector<char>                       carDrowned_;
    void                                    UpdateWater(float dt);
    void                                    UpdateRipples(float dt);
    void                                    RippleSplash(const SimEvent& e);
    void                                    WaterInput(const Character& c, CharacterInput& in) const;
    std::vector<std::unique_ptr<Car>>       cars_;
    int                                     trunkCandidate_ = -1;
    std::vector<size_t>                     carCrashSeen_;
    std::vector<Prop>                       props_;
    std::vector<glm::vec3>                  propPrevVel_;
    std::vector<float>                      propHitCooldown_;
    std::vector<std::unique_ptr<Character>> characters_;
    std::vector<NpcBrain>                   brains_;
    std::unique_ptr<PoliceSquad>            police_;
    ThirdPersonCamera                       camera_;
    Skeleton                                skeleton_;
    AnimSet                                 anims_;
    std::shared_ptr<se::SkinnedModelData>   model_;
    std::string                             modelPath_;
    float                                   modelHeight_ = 0.0f;
    std::vector<std::string>                characterModels_;  // (CharacterModels, once read)
    std::vector<SimEvent>                   events_;
    std::vector<Debris>                     debris_;
    std::unique_ptr<Breakables>             breakables_;
    int                                     debrisSerial_ = 0;
    void                                    UpdateDebris(float dt);
    std::vector<Grenade>                    grenades_;
    std::vector<Blast>                      blasts_;
    int                                     grenadeSerial_ = 0;
    void                                    UpdateGrenades(float dt);
    int                                     propGunLoad_ = 0;
    std::vector<int>                        firedProps_;
    void                                    FireProp(const BulletShot& shot);
    struct KeptRounds {
        int character = -1;
        WeaponModel model = WeaponModel::None;
        int ammo = 0, reserve = 0;
    };
    std::vector<KeptRounds>                 keptRounds_;  // models put away through the menu
    std::vector<ClimbEdge>                  climbEdges_;
    glm::vec3                               aimPoint_{0.0f, 1.5f, 30.0f};
    int                                     aimedCharacter_ = -1;
    double                                  time_ = 0.0;
    int                                     pickCandidate_ = -1;
    bool                                    crouchState_ = false;
    SimTimes                                times_;
};

}  // namespace loco
