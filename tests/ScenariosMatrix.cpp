// Matrix scenarios: the same checks repeated over every combination of what the character holds,
// how it stands and how it moves. Each case prints one summary line; only failures print detail.
//
//   loadout   unarmed | pistol | rifle | pistol + can | rifle + can | crate
//   stance    standing | crouched
//   motion    idle | walk | jog | sprint | 8 directions while aiming
#include "TestKit.h"

using namespace kit;

namespace {

enum class Loadout { None, Pistol, Rifle, PistolCan, RifleCan, Crate };
const char* Name(Loadout l) {
    switch (l) {
        case Loadout::None: return "unarmed";
        case Loadout::Pistol: return "pistol";
        case Loadout::Rifle: return "rifle";
        case Loadout::PistolCan: return "pistol+can";
        case Loadout::RifleCan: return "rifle+can";
        case Loadout::Crate: return "crate";
    }
    return "?";
}
bool HasWeapon(Loadout l) { return l == Loadout::Pistol || l == Loadout::Rifle || l == Loadout::PistolCan || l == Loadout::RifleCan; }
bool HasCan(Loadout l) { return l == Loadout::PistolCan || l == Loadout::RifleCan; }
WeaponKind Kind(Loadout l) { return (l == Loadout::Pistol || l == Loadout::PistolCan) ? WeaponKind::Pistol : WeaponKind::Rifle; }

int Give(Simulation& sim, const PropDef& def, float height = 0.9f, float forward = 0.55f) {
    Character& p   = sim.Player();
    int        idx = sim.AddProp(def, {p.Position() + p.Forward() * forward + kUp * height, kQuatIdentity});
    if (height > 0.3f) sim.Physics().SetKinematic(sim.Props()[idx].body, true);
    PlayerControls c;
    c.interact = true;
    sim.Step(c, kDt);
    Run(sim, 1.5f, nullptr);
    return idx;
}

// Fresh level, player at `marker` holding `l`. Returns false if the loadout could not be set up.
bool Setup(Simulation& sim, Loadout l, const char* marker = "track") {
    sim.Reset();
    sim.TeleportPlayerTo(marker);
    Run(sim, 0.3f, nullptr);
    Character& p = sim.Player();
    if (HasCan(l)) Give(sim, PropLibrary::Can());
    if (HasWeapon(l)) Give(sim, Kind(l) == WeaponKind::Pistol ? PropLibrary::Pistol() : PropLibrary::Rifle());
    if (l == Loadout::Crate) Give(sim, PropLibrary::Crate(), 0.19f, 0.7f);
    Run(sim, 0.4f, nullptr);
    if (HasWeapon(l) && p.Equipped() != Kind(l)) return false;
    if (HasCan(l) && p.ItemInHand(kLeft) < 0) return false;
    if (l == Loadout::Crate && p.TwoHandItem() < 0) return false;
    return true;
}

// What must hold for the things in the hands, whatever the body is doing.
void HoldChecks(Report& r, const Recorder& rec, Loadout l, bool aiming) {
    if (HasWeapon(l)) {
        r.Max("weapon grip to palm max", rec.gripError.Max(), 0.02f, "m");
        r.Max("barrel inside geometry max", rec.muzzleInWall.Max(), 0.01f, "m");
        if (aiming) {
            r.Max("aim error p95", rec.aimError.Pct(0.95f), 3.0f, "deg");
            if (!rec.roll.Empty()) r.Max("sights roll p95", rec.roll.Pct(0.95f), 14.0f, "deg");
        }
        if (!HasCan(l) && (Kind(l) == WeaponKind::Rifle || aiming)) r.Max("support hand off the weapon p95", rec.supportError.Pct(0.95f), 0.04f, "m");
        // The stock in the pocket of the shoulder (the joint lies a few cm inside it), and the
        // eye behind the sights, not looking over them.
        if (Kind(l) == WeaponKind::Rifle && aiming && !rec.stockGap.Empty()) r.Max("stock to shoulder p95", rec.stockGap.Pct(0.95f), 0.14f, "m");
        // The butt plate on the skin of the shoulder: not standing off it, not sunk into it.
        if (Kind(l) == WeaponKind::Rifle && aiming && !rec.plateGap.Empty()) {
            r.Max("butt plate off the shoulder p95", rec.plateGap.Pct(0.95f), 0.012f, "m");
            r.Max("butt plate into the shoulder p95", rec.plateIn.Pct(0.95f), 0.025f, "m");
        }
        if (aiming && !rec.eyeOffSight.Empty()) r.Max("eye off the sight line p95", rec.eyeOffSight.Pct(0.95f), 0.06f, "m");
    }
    if (HasCan(l)) r.Max("can to hand max", rec.itemGap.Max(), 0.14f, "m");
}

// ---------------------------------------------------------------------------------------------
// Start from rest, hold a direction, let go. Works for free movement and for aiming (strafe).
struct MoveCase {
    Loadout   loadout = Loadout::None;
    bool      crouch = false, aim = false, sprint = false, walk = false;
    glm::vec2 dir{0.0f, 1.0f};
};

void StartStopCase(Simulation& sim, Report& r, const MoveCase& mc) {
    if (!Setup(sim, mc.loadout)) {
        r.True("loadout set up", false);
        return;
    }
    Character& p = sim.Player();
    auto ctl = [&](bool moving) {
        PlayerControls c;
        if (moving) c.move = mc.dir;
        c.crouch = mc.crouch;
        c.aim    = mc.aim;
        c.sprint = mc.sprint;
        c.walk   = mc.walk;
        return c;
    };
    Run(sim, 0.9f, [&](float) { return ctl(false); });  // settle into the stance (and raise the weapon)

    const auto& t = p.tuning;
    float       target = mc.walk ? t.walkSpeed : t.jogSpeed;
    if (mc.sprint && !mc.crouch && !mc.aim && mc.loadout != Loadout::Crate) target = t.sprintSpeed;
    if (mc.aim) target = mc.sprint ? t.aimJogSpeed : t.aimSpeed;
    if (mc.loadout == Loadout::Crate) target = std::min(target, t.carrySpeed);
    if (mc.crouch) target = std::min(target, mc.sprint && mc.loadout != Loadout::Crate ? t.crouchRunSpeed : t.crouchSpeed);  // (crouched and sprinting: the crouched run)

    Recorder  rec;
    glm::vec3 from = p.Position();
    float     t90 = -1.0f;
    Run(sim, 2.2f, [&](float) { return ctl(true); }, &rec, [&](float time) {
        if (t90 < 0.0f && glm::length(Flatten(p.Velocity())) >= 0.9f * target) t90 = time;
    });
    glm::vec3 travel = Flatten(p.Position() - from);
    // Steady speed over the last second of the run.
    float steady = 0.0f;
    {
        const auto& v = rec.speed.v;
        int         n = 0;
        for (size_t i = v.size() > 60 ? v.size() - 60 : 0; i < v.size(); ++i, ++n) steady += v[i];
        steady = n ? steady / n : 0.0f;
    }
    // The direction actually travelled, against the one asked for (camera yaw is the track's).
    glm::vec3 wanted  = SafeNormalize(sim.Camera().FlatForward() * mc.dir.y + sim.Camera().FlatRight() * mc.dir.x, kFwd);
    float     offLine = Degrees(std::acos(std::clamp(glm::dot(SafeNormalize(travel, wanted), wanted), -1.0f, 1.0f)));

    glm::vec3 stopFrom = p.Position();
    float     stopT = -1.0f, backwards = 0.0f;
    Recorder  stop;
    Run(sim, 1.6f, [&](float) { return ctl(false); }, &stop, [&](float time) {
        glm::vec3 v = Flatten(p.Velocity());
        if (stopT < 0.0f && glm::length(v) < 0.08f) stopT = time;
        backwards = std::max(backwards, -glm::dot(v, wanted));
    });
    float stopDist = glm::length(Flatten(p.Position() - stopFrom));
    // Settled: the last half second after stopping must be still.
    glm::vec3 restAt = p.Position();
    Recorder  rest;
    Run(sim, 0.5f, [&](float) { return ctl(false); }, &rest);

    r.Max("time to 90% speed", t90 < 0.0f ? 9.0f : t90, target > 4.0f ? 1.1f : 0.8f, "s");
    r.Near("steady speed", steady, target, std::max(0.12f, target * 0.06f), "m/s");
    r.Max("off the asked direction", offLine, 6.0f, "deg");
    r.Max("time to stop", stopT < 0.0f ? 9.0f : stopT, target > 4.0f ? 1.0f : 0.8f, "s");
    r.Max("stopping distance", stopDist, 0.25f + target * 0.33f, "m");
    r.Max("rolls back after stopping", backwards, 0.08f, "m/s");
    r.Max("drift while resting", glm::length(Flatten(p.Position() - restAt)), 0.01f, "m");
    r.Max("rest pose speed max", rest.poseSpeed.Max(), 2.5f, "rad/s");
    r.Max("rest foot slide max", rest.slide.Max(), 0.05f, "m/s");
    r.Max("moving foot slide p95", rec.slide.Pct(0.95f), 0.35f, "m/s");
    // Sprinting goes through a change of gear (jog clip to run clip, another actor's stride): a
    // cut softened by inertialization, which measures rougher than a blend between like clips.
    const float accelLimit = 1300.0f;
    r.Max("start pose accel p99", rec.poseAccel.Pct(0.99f), accelLimit, "rad/s2");
    r.Max("stop pose accel p99", stop.poseAccel.Pct(0.99f), accelLimit, "rad/s2");
    r.Min("foot penetration min", std::min(rec.penetration.Min(), stop.penetration.Min()), -0.06f, "m");
    r.Max("leg stretch max", std::max(rec.stretch.Max(), stop.stretch.Max()), 1.04f);
    r.True("no NaN", rec.nanFrames + stop.nanFrames + rest.nanFrames == 0);
    r.True("stance kept", p.Crouched() == mc.crouch);
    if (mc.aim) {
        // Facing stays with the camera while strafing.
        r.Max("facing off the camera", Degrees(std::abs(AngleDiff(p.Yaw(), sim.Camera().Yaw()))), 6.0f, "deg");
    } else if (glm::length(mc.dir) > 0.1f) {
        r.Max("facing off the travel direction", Degrees(std::abs(AngleDiff(p.Yaw(), YawOf(wanted)))), 12.0f, "deg");
    }
    Recorder all = rec;
    for (float v : stop.gripError.v) all.gripError.Add(v);
    for (float v : stop.muzzleInWall.v) all.muzzleInWall.Add(v);
    for (float v : stop.itemGap.v) all.itemGap.Add(v);
    HoldChecks(r, all, mc.loadout, mc.aim);

    char line[200];
    std::snprintf(line, sizeof(line), "t90 %.2fs  v %.2f/%.2f  stop %.2fs %.2fm  slide95 %.2f  resteps %d+%d  accel99 %4.0f/%4.0f  aim95 %.1f", t90, steady, target, stopT, stopDist,
                  rec.slide.Pct(0.95f), rec.resteps, stop.resteps, rec.poseAccel.Pct(0.99f), stop.poseAccel.Pct(0.99f), rec.aimError.Pct(0.95f));
    r.Summary(line);
}

void StartStopFree(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Gait {
        const char* name;
        bool        walk, sprint, crouch;
    };
    const Gait gaits[] = {{"walk", true, false, false}, {"jog", false, false, false}, {"sprint", false, true, false}, {"crouch", false, false, true}};
    for (Loadout l : {Loadout::None, Loadout::Pistol, Loadout::Rifle, Loadout::PistolCan, Loadout::RifleCan, Loadout::Crate}) {
        for (const Gait& g : gaits) {
            if (l == Loadout::Crate && (g.sprint || g.crouch)) continue;  // both hands full: walking pace only
            MoveCase mc;
            mc.loadout = l;
            mc.walk    = g.walk;
            mc.sprint  = g.sprint;
            mc.crouch  = g.crouch;
            r.prefix   = std::string(Name(l)) + " " + g.name;
            StartStopCase(sim, r, mc);
        }
    }
}

void StartStopAiming(Simulation& sim, Report& r) {
    r.quiet = true;
    const char*     dirName[8] = {"F", "FR", "R", "BR", "B", "BL", "L", "FL"};
    const glm::vec2 dirs[8]    = {{0, 1}, {0.707f, 0.707f}, {1, 0}, {0.707f, -0.707f}, {0, -1}, {-0.707f, -0.707f}, {-1, 0}, {-0.707f, 0.707f}};
    for (Loadout l : {Loadout::Pistol, Loadout::Rifle, Loadout::PistolCan, Loadout::RifleCan}) {
        for (int crouch = 0; crouch < 2; ++crouch) {
            for (int fast = 0; fast < 2; ++fast) {
                for (int d = 0; d < 8; ++d) {
                    MoveCase mc;
                    mc.loadout = l;
                    mc.aim     = true;
                    mc.crouch  = crouch != 0;
                    mc.sprint  = fast != 0;
                    mc.dir     = dirs[d];
                    r.prefix   = std::string(Name(l)) + (crouch ? " crouch" : " stand") + (fast ? " fast " : " slow ") + dirName[d];
                    StartStopCase(sim, r, mc);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Standing still in every combination: nothing may drift, jitter or lose its grip.
void IdleMatrix(Simulation& sim, Report& r) {
    r.quiet = true;
    for (Loadout l : {Loadout::None, Loadout::Pistol, Loadout::Rifle, Loadout::PistolCan, Loadout::RifleCan, Loadout::Crate}) {
        for (int crouch = 0; crouch < 2; ++crouch) {
            for (int aim = 0; aim < 2; ++aim) {
                if (aim && !HasWeapon(l)) continue;
                if (crouch && l == Loadout::Crate) continue;
                r.prefix = std::string(Name(l)) + (crouch ? " crouch" : " stand") + (aim ? " aiming" : " idle");
                if (!Setup(sim, l)) {
                    r.True("loadout set up", false);
                    continue;
                }
                Character& p = sim.Player();
                auto ctl = [&](float) {
                    PlayerControls c;
                    c.crouch = crouch != 0;
                    c.aim    = aim != 0;
                    return c;
                };
                Run(sim, 1.2f, ctl);
                Recorder  rec;
                glm::vec3 at = p.Position();
                Run(sim, 3.0f, ctl, &rec);
                r.Max("drift", glm::length(Flatten(p.Position() - at)), 0.01f, "m");
                r.Max("foot slide max", rec.slide.Max(), 0.06f, "m/s");
                r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 200.0f, "rad/s2");
                r.Max("pose speed max", rec.poseSpeed.Max(), 3.0f, "rad/s");
                r.Min("foot penetration min", rec.penetration.Min(), -0.04f, "m");
                r.True("no NaN", rec.nanFrames == 0);
                r.True("stance kept", p.Crouched() == (crouch != 0));
                float head = p.HeadWorld().y - p.Position().y;
                if (crouch) r.Max("head height", head, 1.30f, "m");
                else r.Min("head height", head, aim ? 1.40f : 1.45f, "m");  // the aiming stance leans in a little
                HoldChecks(r, rec, l, aim != 0);
                char line[160];
                std::snprintf(line, sizeof(line), "head %.2fm  accel99 %3.0f  grip %.3fm  aim95 %.1fdeg  roll95 %.0fdeg  stock95 %.2fm", head, rec.poseAccel.Pct(0.99f),
                              rec.gripError.Max(), rec.aimError.Pct(0.95f), rec.roll.Pct(0.95f), rec.stockGap.Pct(0.95f));
                r.Summary(line);
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Things that change while already moving: gait, stance, aim, weapon. None may pop.
void ChangesWhileMoving(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Change {
        const char* name;
        Loadout     loadout;
        std::function<void(PlayerControls&, float)> apply;  // t is seconds since the change
        float       expectSpeed;                            // < 0: do not check
    };
    const CharacterTuning def;
    std::vector<Change>   changes = {
        {"jog -> sprint", Loadout::None, [](PlayerControls& c, float) { c.sprint = true; }, def.sprintSpeed},
        {"jog -> walk", Loadout::None, [](PlayerControls& c, float) { c.walk = true; }, def.walkSpeed},
        {"jog -> crouch", Loadout::None, [](PlayerControls& c, float) { c.crouch = true; }, def.crouchSpeed},
        {"jog -> reverse", Loadout::None, [](PlayerControls& c, float) { c.move = {0.0f, -1.0f}; }, def.jogSpeed},
        {"jog -> hard left", Loadout::None, [](PlayerControls& c, float) { c.move = {-1.0f, 0.0f}; }, def.jogSpeed},
        {"jog -> jump", Loadout::None, [](PlayerControls& c, float t) { c.jump = t < kDt * 1.5f; }, def.jogSpeed},
        {"pistol jog -> aim", Loadout::Pistol, [](PlayerControls& c, float) { c.aim = true; }, def.aimSpeed},
        {"pistol jog -> aim+fire", Loadout::Pistol, [](PlayerControls& c, float t) {
             c.aim  = true;
             c.fire = std::fmod(t, 0.35f) < 0.1f;
         }, def.aimSpeed},
        {"pistol jog -> holster", Loadout::Pistol, [](PlayerControls& c, float t) { c.equip = t < kDt * 1.5f ? 0 : -1; }, def.jogSpeed},
        {"pistol jog -> crouch+aim", Loadout::Pistol, [](PlayerControls& c, float) {
             c.aim    = true;
             c.crouch = true;
         }, def.crouchSpeed},
        {"rifle jog -> aim", Loadout::Rifle, [](PlayerControls& c, float) { c.aim = true; }, def.aimSpeed},
        {"rifle jog -> aim+fire", Loadout::Rifle, [](PlayerControls& c, float t) {
             c.aim  = true;
             c.fire = t > 0.5f;
         }, def.aimSpeed},
        {"rifle jog -> sprint", Loadout::Rifle, [](PlayerControls& c, float) { c.sprint = true; }, def.sprintSpeed},
        {"rifle+can jog -> aim+fire", Loadout::RifleCan, [](PlayerControls& c, float t) {
             c.aim  = true;
             c.fire = t > 0.5f;
         }, def.aimSpeed},
        {"pistol+can jog -> crouch+aim+fire", Loadout::PistolCan, [](PlayerControls& c, float t) {
             c.aim    = true;
             c.crouch = true;
             c.fire   = std::fmod(t, 0.35f) < 0.1f;
         }, def.crouchSpeed},
    };
    for (const Change& ch : changes) {
        r.prefix = ch.name;
        if (!Setup(sim, ch.loadout)) {
            r.True("loadout set up", false);
            continue;
        }
        Character& p = sim.Player();
        Run(sim, 1.6f, [](float) { return Move(1.0f); });
        Recorder rec;
        Run(sim, 2.6f, [&](float t) {
            PlayerControls c = Move(1.0f);
            ch.apply(c, t);
            return c;
        }, &rec);
        float steady = 0.0f;
        int   n      = 0;
        for (size_t i = rec.speed.v.size() > 40 ? rec.speed.v.size() - 40 : 0; i < rec.speed.v.size(); ++i, ++n) steady += rec.speed.v[i];
        steady = n ? steady / n : 0.0f;
        if (ch.expectSpeed > 0.0f) r.Near("speed after the change", steady, ch.expectSpeed, std::max(0.15f, ch.expectSpeed * 0.08f), "m/s");
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        r.Max("pose accel max", rec.poseAccel.Max(), 6000.0f, "rad/s2");
        r.Max("foot slide p95", rec.slide.Pct(0.95f), 0.4f, "m/s");
        r.Min("foot penetration min", rec.penetration.Min(), -0.06f, "m");
        r.True("no NaN", rec.nanFrames == 0);
        r.True("on its feet", p.State() == BodyState::Locomotion);
        Recorder hold = rec;
        hold.aimError = Stat{};  // aim settles during the change; grip must hold throughout
        HoldChecks(r, hold, ch.loadout, false);
        char line[160];
        std::snprintf(line, sizeof(line), "v %.2f  accel99 %4.0f  max %4.0f  slide95 %.2f  grip %.3f", steady, rec.poseAccel.Pct(0.99f), rec.poseAccel.Max(),
                      rec.slide.Pct(0.95f), rec.gripError.Max());
        r.Summary(line);
    }
}

// ---------------------------------------------------------------------------------------------
// Drawing and holstering: the hand goes to the weapon, the weapon never jumps.
// Holding a weapon, as a person does: the shoulders and arms move with the steps, the fingers
// close round the grip and not into it, aiming puts the eye behind the sights and a rifle's
// stock in the shoulder, up and down as well.
void Hold(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Mode {
        const char* name;
        bool        aim, crouch;
        float       move, pitchDeg;
    };
    const Mode modes[] = {{"stand hip", false, false, 0.0f, 0.0f},    {"walk hip", false, false, 1.0f, 0.0f},     {"walk aim", true, false, 1.0f, 0.0f},      {"crouch walk hip", false, true, 1.0f, 0.0f},
                          {"crouch walk aim", true, true, 1.0f, 0.0f}, {"stand aim", true, false, 0.0f, 0.0f},     {"aim up", true, false, 0.0f, 45.0f},
                          {"aim down", true, false, 0.0f, -40.0f},     {"crouch aim up", true, true, 0.0f, 40.0f}};
    for (WeaponKind kind : {WeaponKind::Pistol, WeaponKind::Rifle}) {
        const bool        rifle = kind == WeaponKind::Rifle;
        const WeaponModel model = rifle ? WeaponModel::Rifle : WeaponModel::Pistol;
        for (const Mode& mode : modes) {
            r.prefix = std::string(rifle ? "rifle " : "pistol ") + mode.name;
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Run(sim, 0.3f, nullptr);
            const int  prop = Give(sim, rifle ? PropLibrary::Rifle() : PropLibrary::Pistol());
            Character& p    = sim.Player();
            r.True("weapon in hand", p.Equipped() == kind);
            auto input = [&](float) {
                const float yaw = p.Yaw();
                sim.Camera().SetAngles(mode.aim ? sim.Camera().Yaw() : yaw, Radians(mode.pitchDeg));
                PlayerControls c = Move(mode.move);
                c.walk           = true;
                c.aim            = mode.aim;
                c.crouch         = mode.crouch;
                return c;
            };
            Run(sim, 1.5f, input);
            const Skeleton&    sk = p.Rig();
            const auto&        m  = sk.Map();
            const char*        slot = mode.aim ? (rifle ? "rifle_aim" : "pistol_aim") : mode.crouch ? (rifle ? "rifle_crouch_idle" : "pistol_crouch_idle") : (rifle ? "rifle_lower" : "pistol_idle");
            std::vector<Xform> ag;
            if (const Clip* clip = sim.Anims().Get(slot)) {
                Pose ap;
                clip->Sample(0.0f, ap, sk);
                ComputeGlobals(sk, ap, ag);
            }
            std::vector<glm::quat> chest, clav[2];
            glm::vec3              lo(1e9f), hi(-1e9f);
            float                  inside = 0.0f, bendOff = 0.0f, offHold = 0.0f, offGrip = 0.0f;
            float                  leftFree = 10.0f, legs = 10.0f, pitchSum = 0.0f;
            float                  offLeft = 0.0f, yawOff = 0.0f;
            int                    leftSamples = 0;
            int                    gripSamples = 0;
            glm::vec3              gunLo(1e9f), gunHi(-1e9f);
            std::vector<glm::vec3> barrels;
            Recorder               rec;
            Run(sim, 2.5f, input, &rec, [&](float) {
                const auto& g = p.Globals();
                chest.push_back(g[m.chest].rot);
                for (int s = 0; s < 2; ++s) clav[s].push_back(glm::conjugate(g[sk[m.clavicle[s]].parent].rot) * g[m.clavicle[s]].rot);
                const glm::vec3 hand = g[m.hand[kRight]].pos - g[m.hips].pos;
                lo = glm::min(lo, hand), hi = glm::max(hi, hand);
                const Xform w = sim.Physics().GetPose(sim.Props()[prop].body);
                const glm::vec3 gunAt = p.World().Inverse().Apply(w.pos) - g[m.hips].pos;
                const glm::quat gun   = p.World().Inverse().rot * w.rot;
                gunLo = glm::min(gunLo, gunAt), gunHi = glm::max(gunHi, gunAt);
                barrels.push_back(gun * glm::vec3(0, 0, 1));
                pitchSum += Degrees(std::asin(std::clamp(barrels.back().y, -1.0f, 1.0f)));
                leftFree = std::min(leftFree, glm::distance(g[m.hand[kLeft]].pos, p.World().Inverse().Apply(w.pos)));
                // The muzzle and the middle of the gun against its own thighs and shins.
                for (const glm::vec3& at : {sim.Props()[prop].def.weapon.muzzle, glm::vec3(0.0f)}) {
                    const glm::vec3 q = p.World().Inverse().Apply(w.Apply(at));
                    for (int s = 0; s < 2; ++s)
                        for (const auto& [from, to] : {std::pair<int, int>{m.thigh[s], m.calf[s]}, std::pair<int, int>{m.calf[s], m.foot[s]}}) {
                            const glm::vec3 a = g[from].pos, b = g[to].pos;
                            const float     t = Saturate(glm::dot(q - a, b - a) / std::max(glm::dot(b - a, b - a), 1e-6f));
                            legs              = std::min(legs, glm::distance(q, a + (b - a) * t));
                        }
                }
                // The hold as authored puts the barrel somewhere: the same grip on the clip's own arm.
                if (!ag.empty()) {
                    const glm::vec3 made = ag[m.hand[kRight]].rot * (glm::conjugate(g[m.hand[kRight]].rot) * gun) * glm::vec3(0, 0, 1);
                    offHold = std::max(offHold, Degrees(std::acos(std::clamp(glm::dot(made, barrels.back()), -1.0f, 1.0f))));
                    yawOff  = std::max(yawOff, std::abs(Degrees(WrapAngle(std::atan2(made.x, made.z) - std::atan2(barrels.back().x, barrels.back().z)))));
                }
                // The support hand's fingers rest on a long gun (its handguard), none of them on air.
                if (rifle)
                    for (int f = 1; f < 5; ++f)
                        for (int k = 1; k < 3; ++k)
                            if (m.finger[kLeft][f][k] >= 0) {
                                const glm::vec3 q    = w.Inverse().Apply((p.World() * g[m.finger[kLeft][f][k]]).pos);
                                offLeft += std::abs(ModelSurface::Of(model).Distance(q) - 0.009f), ++leftSamples;
                            }
                for (int s = 0; s < 2; ++s)
                    for (int f = 0; f < 5; ++f)
                        for (int k = 0; k < 3; ++k)
                            if (m.finger[s][f][k] >= 0) inside = std::max(inside, InModel(model, w.Inverse().Apply((p.World() * g[m.finger[s][f][k]]).pos)));
                // The fingers round the grip touch it: each bone neither through it nor closing on air.
                const Xform toGun = w.Inverse() * p.World();
                for (int f = 2; f < 5; ++f)
                    for (int k = 0; k < 3; ++k)
                        if (m.finger[kRight][f][k] >= 0)
                            offGrip += BoneOffModelGrip(model, toGun.Apply(g[m.finger[kRight][f][k]].pos), toGun.Apply(FingerBoneEnd(sk, g, kRight, f, k))), ++gripSamples;
                if (ag.empty()) return;
                for (int f = 2; f < 5; ++f) {  // the fingers wrapped round the grip
                    float now[3], clip[3];
                    FingerBends(sk, g, kRight, f, now);
                    FingerBends(sk, ag, kRight, f, clip);
                    for (int j = 0; j < 2; ++j) bendOff = std::max(bendOff, std::abs(now[j] - clip[j]));
                }
            });
            auto range = [](const std::vector<glm::quat>& q) {
                float most = 0.0f;
                for (const auto& a : q)
                    for (size_t j = 0; j < q.size(); j += 4) most = std::max(most, Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(a, q[j]))))));
                return most;
            };
            const float chestDeg = range(chest), left = range(clav[0]), right = range(clav[1]), handCm = glm::length(hi - lo) * 100.0f;
            // A pistol not aimed (and not crouched) rides by the side, in one hand.
            const bool low = !rifle && !mode.aim && !mode.crouch;
            if (mode.move > 0.0f) {
                r.Min("chest moves with the steps", chestDeg, 2.0f, "deg");
                r.Max("chest not swinging", chestDeg, 18.0f, "deg");
                r.Min("left shoulder moves", left, 2.0f, "deg");
                r.Min("right shoulder moves", right, 2.0f, "deg");
                r.Max("shoulders not flailing", std::max(left, right), 18.0f, "deg");
                if (!low) r.Max("weapon hand travel", handCm, 18.0f, "cm");
            }
            if (low) {
                r.Max("the pistol points down", pitchSum / static_cast<float>(std::max<size_t>(barrels.size(), 1)), -40.0f, "deg");
                r.Min("the other hand is free of it", leftFree, 0.18f, "m");
                r.Min("the pistol clear of the legs", legs * 100.0f, 8.0f, "cm");
                if (mode.move > 0.0f) r.Min("the gun arm swings as it walks", handCm, 25.0f, "cm");
            }
            float swing = 0.0f;
            for (const auto& a : barrels)
                for (const auto& b : barrels) swing = std::max(swing, Degrees(std::acos(std::clamp(glm::dot(a, b), -1.0f, 1.0f))));
            const float gunCm = glm::length(gunHi - gunLo) * 100.0f;
            // Unaimed, standing: the barrel points where the hold clip points it. (Walking stiffly
            // with it held ready, or the barrel turned off to a side, both look wrong.)
            if (!low && !mode.aim && mode.move == 0.0f) r.Max("barrel off the authored hold", rifle ? yawOff : offHold, 6.0f, "deg");
            if (rifle && !mode.aim) {
                const float pitch = pitchSum / static_cast<float>(std::max<size_t>(barrels.size(), 1));
                r.Max("the muzzle not raised", pitch, 0.0f, "deg");
                r.Min("the muzzle not at the floor", pitch, -25.0f, "deg");
            }
            if (rifle) r.Max("support fingers off the gun", offLeft / static_cast<float>(std::max(leftSamples, 1)) * 1000.0f, 8.0f, "mm");
            if (!low && !mode.aim && !mode.crouch && mode.move > 0.0f) {
                r.Min("the gun moves walking", gunCm, 10.0f, "cm");
                r.Min("the barrel moves walking", swing, 8.0f, "deg");
                r.Max("the barrel not waving", swing, 24.0f, "deg");
            }
            if (mode.aim && mode.move > 0.0f) r.Max("aimed barrel steady walking", swing, 2.0f, "deg");
            r.Max("fingers into the weapon", inside * 1000.0f, 15.0f, "mm");
            r.Max("fingers off the grip", offGrip / static_cast<float>(std::max(gripSamples, 1)) * 1000.0f, 4.0f, "mm");
            r.Max("grip fingers off the authored hold", bendOff, 50.0f, "deg");
            r.Max("weapon grip to palm max", rec.gripError.Max(), 0.02f, "m");
            if (mode.aim) {
                r.True("aim recorded", !rec.eyeOffSight.Empty());
                if (!rec.eyeOffSight.Empty()) r.Max("eye off the sight line p95", rec.eyeOffSight.Pct(0.95f), 0.06f, "m");
                r.Max("aim error p95", rec.aimError.Pct(0.95f), 3.0f, "deg");
                r.Max("support hand off the weapon p95", rec.supportError.Pct(0.95f), 0.03f, "m");
                if (rifle && !rec.stockGap.Empty()) r.Max("stock to shoulder p95", rec.stockGap.Pct(0.95f), 0.14f, "m");
            }
            r.True("no NaN", rec.nanFrames == 0);
            char line[300];
            std::snprintf(line, sizeof(line), "chest %4.1f  shoulders %4.1f %4.1f deg  hand %4.1f cm  gun %4.1f cm %4.1f deg  fingers in %2.0f mm  eye %4.1f cm  support %3.1f cm  off grip %4.1f left %4.1f mm  pitch %4.0f", chestDeg, left, right, handCm, gunCm, swing,
                          inside * 1000.0f, rec.eyeOffSight.Empty() ? 0.0f : rec.eyeOffSight.Pct(0.95f) * 100.0f, rec.supportError.Empty() ? 0.0f : rec.supportError.Pct(0.95f) * 100.0f, offGrip / static_cast<float>(std::max(gripSamples, 1)) * 1000.0f,
                          offLeft / static_cast<float>(std::max(leftSamples, 1)) * 1000.0f, pitchSum / static_cast<float>(std::max<size_t>(barrels.size(), 1)));
            r.Summary(line);
        }
    }
}

// The drawn weapon is one piece: what hangs below it (grip, magazine) reaches into the body
// with every corner of its top, or it shows as a part floating under the gun.
void PartsJoined(Simulation&, Report& r) {
    for (WeaponKind kind : {WeaponKind::Pistol, WeaponKind::Rifle}) {
        const auto& parts = PropLibrary::Parts(kind);
        r.prefix          = kind == WeaponKind::Pistol ? "pistol" : "rifle";
        for (size_t i = 0; i < parts.size(); ++i) {
            const WeaponPart& part = parts[i];
            if (part.centre.y > -0.03f) continue;  // not a hanging part
            float worst = -1.0f;
            for (float x : {-1.0f, 1.0f})
                for (float z : {-1.0f, 1.0f}) {
                    const glm::vec3 corner = part.centre + glm::angleAxis(Radians(part.tiltDeg), glm::vec3(1, 0, 0)) * (part.half * glm::vec3(x * 0.6f, 1.0f, z));
                    float           gap    = 1.0f;
                    for (size_t j = 0; j < parts.size(); ++j)
                        if (j != i && parts[j].centre.y > -0.03f) gap = std::min(gap, PartDistance(parts[j], corner));
                    worst = std::max(worst, gap);
                }
            r.Max(i == 0 ? "gap between the grip and the body" : "gap between the magazine and the body", worst * 1000.0f, 0.0f, "mm");
        }
    }
}

// A shot asked for with the pistol carried by the side: it comes up first, quickly.
void FireFromLow(Simulation& sim, Report& r) {
    r.quiet = true;
    for (float move : {0.0f, 1.0f}) {
        r.prefix = move > 0.0f ? "walking" : "standing";
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        int        prop = Give(sim, PropLibrary::Pistol());
        Character& p    = sim.Player();
        Run(sim, 1.5f, [&](float) {
            PlayerControls c = Move(move);
            c.walk           = true;
            return c;
        });
        const int   ammo = sim.Props()[prop].ammo;
        float       left = -1.0f, off = 180.0f, jump = 0.0f;
        glm::vec3   prev = sim.Physics().GetPose(sim.Props()[prop].body).pos;
        Run(sim, 0.8f, [&](float t) {
            PlayerControls c = Move(move);
            c.walk           = true;
            c.fire           = t < 0.05f;
            return c;
        }, nullptr, [&](float t) {
            const Xform w = sim.Physics().GetPose(sim.Props()[prop].body);
            jump          = std::max(jump, glm::length(w.pos - prev) - glm::length(p.Velocity()) * kDt);
            prev          = w.pos;
            if (left < 0.0f && sim.Props()[prop].ammo < ammo) {
                left = t;
                off  = p.Metrics().aimErrorDeg;  // muzzle against the camera's aim
            }
        });
        r.True("the shot leaves", left >= 0.0f);
        r.Max("time to the shot", left < 0.0f ? 9.0f : left, 0.35f, "s");
        r.Max("barrel off the target when it leaves", off, 8.0f, "deg");
        r.Max("weapon travel per tick", jump, 0.13f, "m");
        char line[120];
        std::snprintf(line, sizeof(line), "shot after %.2fs  barrel off %4.1f deg  weapon jump %.3fm", left, off, jump);
        r.Summary(line);
    }
}

// Firing: the index has its pad on the trigger while aiming, pulls it back for a shot and lies
// outside the guard when not aiming; the shot's clip jolts the shoulders.
void TriggerAndFireClip(Simulation& sim, Report& r) {
    r.quiet = true;
    for (WeaponKind kind : {WeaponKind::Pistol, WeaponKind::Rifle}) {
        r.prefix = kind == WeaponKind::Pistol ? "pistol" : "rifle";
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        int        prop = Give(sim, kind == WeaponKind::Pistol ? PropLibrary::Pistol() : PropLibrary::Rifle());
        Character& p    = sim.Player();
        const auto& m   = p.Rig().Map();
        const Prop& gun = sim.Props()[prop];
        // the middle of the index's last segment, in the weapon's frame
        auto pad = [&]() {
            const auto&     g   = p.Globals();
            const int       c   = m.finger[kRight][1][2], b = m.finger[kRight][1][1];
            const glm::vec3 tip = g[c].Apply(glm::conjugate(p.Rig()[c].bindGlobal.rot) * ((p.Rig()[c].bindGlobal.pos - p.Rig()[b].bindGlobal.pos) * 0.8f));
            return sim.Physics().GetPose(gun.body).Inverse().Apply(p.World().Apply((g[c].pos + tip) * 0.5f));
        };
        Run(sim, 1.5f, nullptr);
        r.Min("not aiming, the index beside the guard", -pad().x * 1000.0f, 12.0f, "mm");
        Run(sim, 1.2f, [](float) {
            PlayerControls c;
            c.aim = true;
            return c;
        });
        const glm::vec3 rest = pad();
        const glm::vec3 face = gun.def.weapon.trigger + glm::vec3(0.0f, 0.0f, 0.008f);
        r.Max("aiming, the pad from the trigger", glm::distance(rest, face) * 1000.0f, 6.0f, "mm");
        const glm::quat clav  = p.Globals()[m.clavicle[kRight]].rot;
        const int       ammo  = gun.ammo;
        float           back  = 0.0f, jolt = 0.0f, released = 0.0f;
        Run(sim, 0.7f, [](float t) {
            PlayerControls c;
            c.aim  = true;
            c.fire = t < 0.05f;
            return c;
        }, nullptr, [&](float t) {
            back = std::max(back, rest.z - pad().z);
            jolt = std::max(jolt, Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(clav, p.Globals()[m.clavicle[kRight]].rot))))));
            if (t > 0.6f) released = std::abs(rest.z - pad().z);
        });
        r.True("a shot left", gun.ammo < ammo);
        r.Min("the finger pulls the trigger", back * 1000.0f, 4.0f, "mm");
        r.Max("and lets it go", released * 1000.0f, 2.0f, "mm");
        r.Min("the shot jolts the shoulder", jolt, 0.8f, "deg");
        r.Max("without throwing it", jolt, 9.0f, "deg");
        char line[160];
        std::snprintf(line, sizeof(line), "pad from trigger %4.1f mm  pull %4.1f mm  shoulder %4.1f deg", glm::distance(rest, face) * 1000.0f, back * 1000.0f, jolt);
        r.Summary(line);
    }
}

// A joint's turn away from how it stands in the bind pose, split into the twist about `along` (the
// bone that comes into it, in the joint's bind frame) and the swing of the rest, in degrees.
void TwistSwing(const Character& p, int joint, const glm::vec3& along, float& twist, float& swing) {
    const auto&     g      = p.Globals();
    const auto&     sk     = p.Skel();
    const int       parent = sk[joint].parent;
    const glm::quat rel    = glm::conjugate(g[static_cast<size_t>(parent)].rot) * g[static_cast<size_t>(joint)].rot;
    const glm::quat bind   = glm::conjugate(sk[parent].bindGlobal.rot) * sk[joint].bindGlobal.rot;
    glm::quat       d      = glm::normalize(glm::conjugate(bind) * rel);
    if (d.w < 0.0f) d = -d;
    const glm::vec3 a  = glm::normalize(along);
    const float     t  = 2.0f * std::atan2(glm::dot(glm::vec3(d.x, d.y, d.z), a), d.w);
    const glm::quat sw = glm::normalize(d * glm::conjugate(glm::angleAxis(t, a)));
    twist              = Degrees(std::abs(WrapAngle(t)));
    swing              = Degrees(2.0f * std::acos(std::clamp(std::abs(sw.w), 0.0f, 1.0f)));
}

// Nearest distance between the segments a0-a1 and b0-b1 (sampled: close enough for a check).
float SegmentGap(const glm::vec3& a0, const glm::vec3& a1, const glm::vec3& b0, const glm::vec3& b1) {
    float best = 1e9f;
    for (int i = 0; i <= 16; ++i) {
        const glm::vec3 a  = glm::mix(a0, a1, static_cast<float>(i) / 16.0f);
        const glm::vec3 ab = b1 - b0;
        const float     t  = std::clamp(glm::dot(a - b0, ab) / std::max(glm::dot(ab, ab), 1e-6f), 0.0f, 1.0f);
        best               = std::min(best, glm::length(a - (b0 + ab * t)));
    }
    return best;
}

void DrawHolster(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Mode {
        const char* name;
        bool        crouch;
        float       move;
        bool        jog  = false;
        float       turn = 0.0f;  // rad/s the camera is swung, one way and back every 0.8 s
        bool        sprint = false;
    };
    // (Jogging: the arm's swing took the reach over the shoulder past half a turn from where it was
    // going, and the elbow went from in front of the shoulder to behind it in a tick.)
    // (Turning: the mouse swung at some 290 degrees a second as the weapon goes away or comes out;
    // the body turns under the reach, and the arm's limits on how fast it turns are the body's.)
    for (const Mode& mode : {Mode{"standing", false, 0.0f}, Mode{"walking", false, 1.0f}, Mode{"crouched", true, 0.0f}, Mode{"jogging", false, 1.0f, true},
                             Mode{"walking, camera turning", false, 1.0f, false, 5.0f}, Mode{"jogging, camera turning", false, 1.0f, true, 5.0f},
                             Mode{"sprinting", false, 1.0f, true, 0.0f, true}}) {
        for (WeaponKind kind : {WeaponKind::Pistol, WeaponKind::Rifle}) {
            r.prefix = std::string(kind == WeaponKind::Pistol ? "pistol " : "rifle ") + mode.name;
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Run(sim, 0.3f, nullptr);
            int        prop = Give(sim, kind == WeaponKind::Pistol ? PropLibrary::Pistol() : PropLibrary::Rifle());
            Character& p    = sim.Player();
            auto base = [&](float t) {
                PlayerControls c = Move(mode.move);
                c.walk           = !mode.jog;
                c.crouch         = mode.crouch;
                c.sprint         = mode.sprint;  // (as the police draw, running after someone)
                c.lookYaw        = (std::fmod(t, 0.8f) < 0.4f ? 1.0f : -1.0f) * mode.turn * kDt;
                return c;
            };
            // What an arm can do, read off the right arm on every tick the hand is going to the
            // weapon's place or back: the upper arm no further behind the body than a shoulder
            // lets it, the elbow not folded shut, the hand not past the spine behind the back.
            float armBehind = 0.0f, elbowLeast = 180.0f, handAcross = -1.0f, behindAt = 0.0f;
            // ... and the wrist and the forearm: how far the hand is bent off the forearm and the
            // forearm wrung round, against what they do in a person (wrist some 75 degrees either
            // way, the forearm turned some 90 from its rest, the upper arm about its own length 90).
            float wristBend = 0.0f, wristTwist = 0.0f, foreTwist = 0.0f, upperTwist = 0.0f, worstAt[4] = {};
            float elbowBack = 0.0f;  // degrees folded the wrong way about the upper arm's hinge (a broken arm)
            // How fast the upper arm and the forearm turn about themselves, degrees in a tick: a tick's
            // turn is small and means one thing whichever way the arm went (the turn counted off the
            // bind pose does not, below). An arm spun round is what a contorted reach looks like.
            float     upperSpin = 0.0f, foreSpin = 0.0f, armSpinAt[2] = {};
            glm::quat upperWas, foreWas;
            bool      spinPrev = false;
            // ... and the other arm, all the while: its hand lets go of the weapon as it goes away and
            // takes it as it comes out, after the draw if the weapon is still on its way. (It took a
            // rifle off the back while it was still 0.84 m away, crouched: the forearm turned 30
            // degrees in a tick, the arm flung round to it on the little of the reach it had.)
            float     supportSpin[2] = {}, supportSpinAt[2] = {};
            glm::quat supportWas[2];
            bool      supportPrev = false;
            float clock = 0.0f;
            // How much the body turned while the weapon went away or came out (the turning modes
            // have to turn it, or they test nothing the others do not).
            float yawWas = p.Yaw(), turned = 0.0f, turnRate = 0.0f;
            auto  arm = [&]() {
                clock += kDt;
                {
                    const float d = std::abs(AngleDiff(p.Yaw(), yawWas));
                    if (p.Drawing()) turned += d, turnRate = std::max(turnRate, d / kDt);
                    yawWas = p.Yaw();
                }
                {
                    const auto& sk  = p.Skel();
                    const auto& hm  = sk.Map();
                    const auto& g   = p.Globals();
                    const int   j[2] = {hm.upperArm[kLeft], hm.lowerArm[kLeft]}, child[2] = {hm.lowerArm[kLeft], hm.hand[kLeft]};
                    for (int b = 0; b < 2; ++b) {
                        const glm::quat now = glm::conjugate(g[static_cast<size_t>(sk[j[b]].parent)].rot) * g[static_cast<size_t>(j[b])].rot;
                        if (supportPrev) {
                            const glm::vec3 along = glm::conjugate(sk[j[b]].bindGlobal.rot) * SafeNormalize(sk[child[b]].bindGlobal.pos - sk[j[b]].bindGlobal.pos, glm::vec3(1.0f, 0.0f, 0.0f));
                            glm::quat       d     = glm::normalize(glm::conjugate(supportWas[b]) * now);
                            if (d.w < 0.0f) d = -d;
                            if (const float a = Degrees(std::abs(2.0f * std::atan2(glm::dot(glm::vec3(d.x, d.y, d.z), along), d.w))); a > supportSpin[b]) supportSpin[b] = a, supportSpinAt[b] = clock;
                        }
                        supportWas[b] = now;
                    }
                    supportPrev = true;
                }
                if (!p.Drawing()) {
                    spinPrev = false;
                    return;
                }
                {
                    const auto&     sk = p.Skel();
                    const auto&     hm = sk.Map();
                    const auto&     g  = p.Globals();
                    auto            rel = [&](int j) { return glm::conjugate(g[static_cast<size_t>(sk[j].parent)].rot) * g[static_cast<size_t>(j)].rot; };
                    auto            spin = [&](const glm::quat& was, const glm::quat& now, int j, int child) {
                        const glm::vec3 along = glm::conjugate(sk[j].bindGlobal.rot) * SafeNormalize(sk[child].bindGlobal.pos - sk[j].bindGlobal.pos, glm::vec3(1.0f, 0.0f, 0.0f));
                        glm::quat       d     = glm::normalize(glm::conjugate(was) * now);
                        if (d.w < 0.0f) d = -d;
                        return Degrees(std::abs(2.0f * std::atan2(glm::dot(glm::vec3(d.x, d.y, d.z), along), d.w)));
                    };
                    const glm::quat upperNow = rel(hm.upperArm[kRight]), foreNow = rel(hm.lowerArm[kRight]);
                    if (spinPrev) {
                        if (const float a = spin(upperWas, upperNow, hm.upperArm[kRight], hm.lowerArm[kRight]); a > upperSpin) upperSpin = a, armSpinAt[0] = clock;
                        if (const float a = spin(foreWas, foreNow, hm.lowerArm[kRight], hm.hand[kRight]); a > foreSpin) foreSpin = a, armSpinAt[1] = clock;
                    }
                    upperWas = upperNow, foreWas = foreNow, spinPrev = true;
                }
                const auto&     hm = p.Skel().Map();
                const auto&     g  = p.Globals();
                {
                    const auto&     sk   = p.Skel();
                    const glm::vec3 fore = sk[hm.hand[kRight]].bindGlobal.pos - sk[hm.lowerArm[kRight]].bindGlobal.pos;
                    {
                        // (As the pose audit judges an elbow: the fold's normal against the hinge.)
                        const size_t    ua = static_cast<size_t>(hm.upperArm[kRight]), la = static_cast<size_t>(hm.lowerArm[kRight]), hd = static_cast<size_t>(hm.hand[kRight]);
                        const glm::vec3 u = g[la].pos - g[ua].pos, f = g[hd].pos - g[la].pos;
                        const float     flex = Degrees(std::acos(std::clamp(glm::dot(SafeNormalize(u, kUp), SafeNormalize(f, kUp)), -1.0f, 1.0f)));
                        const glm::vec3 ub = sk[hm.lowerArm[kRight]].bindGlobal.pos - sk[hm.upperArm[kRight]].bindGlobal.pos;
                        const glm::vec3 hinge = (g[ua].rot * glm::conjugate(sk[hm.upperArm[kRight]].bindGlobal.rot)) * SafeNormalize(glm::cross(SafeNormalize(ub, kUp), kFwd), kUp);
                        const glm::vec3 n     = glm::cross(SafeNormalize(u, kUp), SafeNormalize(f, kUp));
                        if (flex > 25.0f && glm::length(n) > 1e-4f && glm::dot(glm::normalize(n), hinge) < -0.6f) elbowBack = std::max(elbowBack, flex);
                    }
                    const glm::vec3 up   = sk[hm.lowerArm[kRight]].bindGlobal.pos - sk[hm.upperArm[kRight]].bindGlobal.pos;
                    float tw, sw;
                    TwistSwing(p, hm.hand[kRight], glm::conjugate(sk[hm.hand[kRight]].bindGlobal.rot) * fore, tw, sw);
                    if (sw > wristBend) wristBend = sw, worstAt[0] = clock;
                    if (tw > wristTwist) wristTwist = tw, worstAt[1] = clock;
                    TwistSwing(p, hm.lowerArm[kRight], glm::conjugate(sk[hm.lowerArm[kRight]].bindGlobal.rot) * fore, tw, sw);
                    if (tw > foreTwist) foreTwist = tw, worstAt[2] = clock;
                    TwistSwing(p, hm.upperArm[kRight], glm::conjugate(sk[hm.upperArm[kRight]].bindGlobal.rot) * up, tw, sw);
                    if (tw > upperTwist) upperTwist = tw, worstAt[3] = clock;
                }
                const glm::vec3 sh = g[static_cast<size_t>(hm.upperArm[kRight])].pos, el = g[static_cast<size_t>(hm.lowerArm[kRight])].pos, ha = g[static_cast<size_t>(hm.hand[kRight])].pos;
                const glm::vec3 u = SafeNormalize(el - sh, -kUp), f = SafeNormalize(ha - el, -kUp);
                // (Behind the trunk as it is leaning, not behind the upright.)
                const size_t    chest = static_cast<size_t>(hm.chest);
                const glm::vec3 inTrunk = glm::conjugate(g[chest].rot * glm::conjugate(p.Skel()[hm.chest].bindGlobal.rot)) * u;
                if (const float behind = Degrees(std::asin(std::clamp(-inTrunk.z, -1.0f, 1.0f))); behind > armBehind) armBehind = behind, behindAt = clock;
                elbowLeast = std::min(elbowLeast, Degrees(std::acos(std::clamp(glm::dot(-u, f), -1.0f, 1.0f))));
                if (ha.z < g[static_cast<size_t>(hm.chest)].pos.z - 0.05f) handAcross = std::max(handAcross, ha.x);
            };
            // Holster.
            Recorder  rec;
            float     holsterTime = -1.0f, weaponJump = 0.0f, t0 = 0.0f, jumpAt = 0.0f;
            int       tick = 0;
            glm::vec3 prev = sim.Physics().GetPose(sim.Props()[prop].body).pos;
            // The weapon's turn per tick, and how near its length comes to the head and to the line
            // of the spine (through them: the body would be cut by it).
            glm::quat prevRot  = sim.Physics().GetPose(sim.Props()[prop].body).rot;
            float     spinMost = 0.0f, headGap = 9.0f, spineGap = 9.0f, spinAt = 0.0f, headAt = 0.0f, spineAt = 0.0f;
            // The hand's own travel per tick (before it has the weapon too).
            glm::vec3 palmPrev = p.PalmWorld(kRight);
            float     handMost = 0.0f, handAt = 0.0f;
            auto track = [&](float) {
                const Xform pose = sim.Physics().GetPose(sim.Props()[prop].body);
                {
                    const glm::vec3 palmNow = p.PalmWorld(kRight);
                    const float     step    = glm::length(palmNow - palmPrev) - glm::length(p.Velocity()) * kDt;
                    if (step > handMost) handMost = step, handAt = static_cast<float>(tick + 1) * kDt;
                    palmPrev = palmNow;
                }
                {
                    const float spin = Degrees(2.0f * std::acos(std::clamp(std::abs(glm::dot(pose.rot, prevRot)), 0.0f, 1.0f)));
                    if (spin > spinMost) spinMost = spin, spinAt = static_cast<float>(tick + 1) * kDt;
                    prevRot = pose.rot;
                    const WeaponDef& w   = sim.Props()[prop].def.weapon;
                    const glm::vec3  a   = pose.Apply(w.butt), b = pose.Apply(w.muzzle);
                    const auto&      hm  = p.Skel().Map();
                    const glm::vec3  hd  = p.BoneWorld(hm.head).Apply(glm::vec3(0.0f));
                    const glm::vec3  top = p.BoneWorld(hm.head).pos + (p.BoneWorld(hm.head).rot * glm::conjugate(p.Skel()[hm.head].bindGlobal.rot)) * glm::vec3(0.0f, 0.09f, 0.02f);
                    const float      gh  = SegmentGap(a, b, hd, top);
                    if (gh < headGap) headGap = gh, headAt = static_cast<float>(tick + 1) * kDt;
                    const float gs = SegmentGap(a, b, p.BoneWorld(hm.hips).pos, p.BoneWorld(hm.chest).pos);
                    if (gs < spineGap) spineGap = gs, spineAt = static_cast<float>(tick + 1) * kDt;
                }
                glm::vec3 now = pose.pos;
                // Movement of the weapon beyond what the character itself moved this tick.
                float step = glm::length(now - prev) - glm::length(p.Velocity()) * kDt;
                ++tick;
                if (step > weaponJump) {
                    weaponJump = step;
                    jumpAt     = static_cast<float>(tick) * kDt;
                }
                prev = now;
            };
            Run(sim, 1.2f, [&](float t) {
                PlayerControls c = base(t);
                c.equip          = t < kDt * 1.5f ? 0 : -1;
                return c;
            }, &rec, [&](float t) {
                track(t);
                arm();
                if (holsterTime < 0.0f && p.Equipped() == WeaponKind::None && !p.Drawing()) holsterTime = t;
            });
            r.Max("holster time", holsterTime < 0.0f ? 9.0f : holsterTime, 0.8f, "s");
            r.True("weapon holstered", p.Equipped() == WeaponKind::None);
            // Draw.
            float drawTime = -1.0f, handToHolster = 10.0f;
            Run(sim, 1.4f, [&](float t) {
                PlayerControls c = base(t);
                c.equip          = t < kDt * 1.5f ? (kind == WeaponKind::Pistol ? 1 : 2) : -1;
                return c;
            }, &rec, [&](float t) {
                track(t);
                arm();
                if (p.Equipped() == WeaponKind::None) {
                    // How close the hand gets to the holstered weapon's grip before taking it.
                    glm::vec3 grip = sim.Physics().GetPose(sim.Props()[prop].body).Apply(sim.Props()[prop].def.grip);
                    handToHolster  = std::min(handToHolster, glm::distance(grip, p.PalmWorld(kRight)));
                }
                if (drawTime < 0.0f && p.Equipped() == kind && !p.Drawing()) drawTime = t;
            });
            (void)t0;
            // Asked for quicker draws, they went from 0.66 s (pistol) and 0.92 s (rifle) to 0.58 and 0.80:
            // kept there, two ticks over. Crouched, the rifle waits up to a tenth more for the hand to
            // come round the back (0.90 s): no slower than the old draw even so.
            const float drawMost = kind == WeaponKind::Pistol ? 0.60f : mode.crouch ? 0.92f : 0.84f;
            r.Max("draw time", drawTime < 0.0f ? 9.0f : drawTime, drawMost, "s");
            r.True("weapon in hand", p.Equipped() == kind);
            r.Max("hand to holstered weapon", handToHolster, kind == WeaponKind::Pistol ? 0.07f : 0.16f, "m");
            r.Max("weapon travel per tick", weaponJump, 0.13f, "m");  // under 8 m/s: a fast hand, not a teleport
            r.Max("hand travel per tick", handMost, 0.13f, "m");
            // The weapon past the head, not through it: off the line from the head's base to its
            // crown by the head's half width and some of the weapon's.
            if (kind == WeaponKind::Rifle) r.Min("weapon off the head", headGap, 0.10f, "m");
            // A wrist bends some 80 degrees either way (the hand on a rifle at the back, crouched, went to 93).
            r.Max("wrist bent, the most", wristBend, 82.0f, "deg");
            r.Max("grip error at the end", p.Metrics().gripError, 0.02f, "m");
            r.Max("upper arm behind the body, the most", armBehind, 45.0f, "deg");
            r.Min("elbow, the most folded", elbowLeast, 22.0f, "deg");
            r.Max("hand past the spine behind the back", handAcross, 0.03f, "m");
            r.Max("elbow folded the wrong way", elbowBack, 0.0f, "deg");
            // An arm spun round about itself: the upper arm no faster than recorded people turn it
            // in a run's turn or a mantle (12 to 15 degrees a tick, `loco_tests probe twist all rate`;
            // a throw goes to 26), the forearm no faster than some 700 degrees a second (it flipped
            // 25 degrees in a tick as the hand's wrist limits opened in a tick, and 12 as its wring
            // fell through none near half a turn).
            // (Standing, the body does not follow the camera: the turning modes move, so that it turns.)
            if (mode.turn > 0.0f) r.Min("body turned while the weapon went away or came out", Degrees(turned), 90.0f, "deg");
            r.Max("upper arm spun about itself in a tick", upperSpin, 13.0f, "deg");
            r.Max("forearm spun about itself in a tick", foreSpin, 12.0f, "deg");
            r.Max("other arm: upper arm spun about itself in a tick", supportSpin[0], 13.0f, "deg");
            r.Max("other arm: forearm spun about itself in a tick", supportSpin[1], 12.0f, "deg");
            std::printf("##   %-28s other arm spun per tick: upper arm %4.1f (%.2fs), forearm %4.1f (%.2fs)\n", r.prefix.c_str(), supportSpin[0], supportSpinAt[0], supportSpin[1], supportSpinAt[1]);
            // (The upper arm's turn about itself is printed, not held to a limit: counted off the bind
            // pose, a hand put behind the head with the elbow up reads some 136 degrees on its own
            // (Codman's paradox: the turn depends on the way the arm went up), and no recorded clip
            // reaches behind the head to say what a person goes to: `loco_tests probe twist all` has
            // 89.5 at most, a climb. The rifle at the back reads 150 here, a hand behind the head.)
            std::printf("##   %-28s spun per tick: upper arm %4.1f (%.2fs), forearm %4.1f (%.2fs)\n", r.prefix.c_str(), upperSpin, armSpinAt[0], foreSpin, armSpinAt[1]);
            std::printf("##   %-28s body turned while drawing or putting away: %4.0f deg, at most %4.0f deg/s\n", r.prefix.c_str(), Degrees(turned), Degrees(turnRate));
            std::printf("##   %-28s wrist bent %3.0f (%.2fs) wrung %3.0f (%.2fs), forearm wrung %3.0f (%.2fs), upper arm wrung %3.0f (%.2fs) | weapon turn %4.1f deg/tick (%.2fs), to the head %.3f m (%.2fs), to the spine %.3f m (%.2fs), hand %.3f m/tick (%.2fs), upper arm behind %.0f (%.2fs)\n",
                        r.prefix.c_str(), wristBend, worstAt[0], wristTwist, worstAt[1], foreTwist, worstAt[2], upperTwist, worstAt[3], spinMost, spinAt, headGap, headAt, spineGap, spineAt, handMost, handAt, armBehind, behindAt);
            // Reaching over the shoulder for a slung rifle is a big, quick arm movement.
            r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), kind == WeaponKind::Rifle ? 2400.0f : 1900.0f, "rad/s2");
            r.Max("pose accel max", rec.poseAccel.Max(), 6000.0f, "rad/s2");
            r.True("no NaN", rec.nanFrames == 0);
            char line[160];
            std::snprintf(line, sizeof(line), "holster %.2fs  draw %.2fs  hand-to-holster %.3fm  weapon jump %.3fm at %.2fs  accel99 %4.0f", holsterTime, drawTime, handToHolster,
                          weaponJump, jumpAt, rec.poseAccel.Pct(0.99f));
            r.Summary(line);
        }
    }
    // Pistol -> rifle swap: one goes back before the other comes out.
    r.prefix = "swap pistol -> rifle";
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Run(sim, 0.3f, nullptr);
    Give(sim, PropLibrary::Pistol());
    Give(sim, PropLibrary::Rifle());
    Character& p = sim.Player();
    float      swapTime = -1.0f;
    bool       bothOut  = false, emptyHanded = false;
    // The hand's own travel in a tick (past what the body moved): from one holster to the other it
    // goes, it is not put there.
    glm::vec3  palmBefore = p.PalmWorld(kRight);
    float      palmJump   = 0.0f, palmClock = 0.0f, palmAt = 0.0f;
    auto       palm       = [&]() {
        const glm::vec3 now  = p.PalmWorld(kRight);
        const float     step = glm::length(now - palmBefore) - glm::length(p.Velocity()) * kDt;
        palmClock += kDt;
        if (step > palmJump) palmJump = step, palmAt = palmClock;
        palmBefore = now;
    };
    Run(sim, 2.0f, [&](float t) {
        PlayerControls c;
        c.equip = t < kDt * 1.5f ? 2 : -1;
        return c;
    }, nullptr, [&](float t) {
        palm();
        if (p.Equipped() == WeaponKind::None) emptyHanded = true;
        if (p.Equipped() == WeaponKind::Rifle && !emptyHanded) bothOut = true;
        if (swapTime < 0.0f && p.Equipped() == WeaponKind::Rifle && !p.Drawing()) swapTime = t;
    });
    r.Max("hand travel per tick", palmJump, 0.13f, "m");
    // Put away and drawn again before the hand has got back from the holster.
    for (int kind = 1; kind <= 2; ++kind) {
        r.prefix   = kind == 1 ? "pistol, drawn again at once" : "rifle, drawn again at once";
        palmJump   = 0.0f;
        palmClock  = 0.0f;
        palmBefore = p.PalmWorld(kRight);
        float done = -1.0f;
        Run(sim, 1.6f, [&](float t) {
            PlayerControls c;
            if (t < kDt * 1.5f) c.equip = kind;
            if (done >= 0.0f && t > done + 0.12f && t < done + 0.12f + kDt * 1.5f) c.equip = 0;
            return c;
        }, nullptr, [&](float t) {
            palm();
            if (done < 0.0f && p.Equipped() == static_cast<WeaponKind>(kind) && !p.Drawing()) done = t;
        });
        float back = -1.0f;
        Run(sim, 1.4f, [&](float t) {
            PlayerControls c;
            if (back >= 0.0f && t > back + 0.1f && t < back + 0.1f + kDt * 1.5f) c.equip = kind;
            return c;
        }, nullptr, [&](float t) {
            palm();
            if (back < 0.0f && p.Equipped() == WeaponKind::None && !p.Drawing()) back = t;
        });
        r.True("in hand again", p.Equipped() == static_cast<WeaponKind>(kind));
        r.Max("hand travel per tick", palmJump, 0.13f, "m");
        std::printf("##   %-28s hand travel %.3f m at %.2f s (drawn at %.2f, put away at %.2f, drawn again at %.2f)\n", r.prefix.c_str(), palmJump, palmAt, done, 1.6f + back,
                    1.6f + back + 0.1f);
    }
    r.prefix = "swap pistol -> rifle";
    r.Max("swap time", swapTime < 0.0f ? 9.0f : swapTime, 1.9f, "s");
    r.True("pistol put away before the rifle comes out", emptyHanded && !bothOut);
    r.Max("holstered pistol to thigh", glm::distance(sim.Physics().GetPose(sim.Props()[p.WeaponProp(WeaponKind::Pistol)].body).pos,
                                                       p.BoneWorld(p.Skel().Map().thigh[kRight]).pos), 0.32f, "m");
}

// ---------------------------------------------------------------------------------------------
// Does the barrel point at what the crosshair is on, and does the bullet land there?
void AimAccuracy(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Target {
        const char* name;
        float       yawDeg, pitchDeg;
    };
    const Target targets[] = {{"level ahead", 0, 0},   {"up 20", 0, 20},      {"up 40", 0, 40},      {"down 20", 0, -20},
                              {"down 35", 0, -35},     {"left 60", 60, 0},    {"right 60", -60, 0},  {"left 120 up 15", 120, 15},
                              {"behind", 180, 0},      {"right 90 down 15", -90, -15}};
    for (Loadout l : {Loadout::Pistol, Loadout::Rifle, Loadout::PistolCan, Loadout::RifleCan}) {
        for (int crouch = 0; crouch < 2; ++crouch) {
            if (!Setup(sim, l, "spawn")) {
                r.prefix = Name(l);
                r.True("loadout set up", false);
                continue;
            }
            Character& p = sim.Player();
            for (const Target& tg : targets) {
                r.prefix = std::string(Name(l)) + (crouch ? " crouch " : " stand ") + tg.name;
                // Swing the camera there the way a player would (a quick turn, not a teleport).
                float yaw0 = sim.Camera().Yaw(), pitch0 = sim.Camera().Pitch();
                float yaw1 = Radians(tg.yawDeg), pitch1 = Radians(tg.pitchDeg);
                Recorder turn;
                Run(sim, 0.5f, [&](float t) {
                    float k = SmoothStep01(t / 0.35f);
                    sim.Camera().SetAngles(yaw0 + AngleDiff(yaw1, yaw0) * k, Lerp(pitch0, pitch1, k));
                    PlayerControls c;
                    c.aim    = true;
                    c.crouch = crouch != 0;
                    return c;
                }, &turn);
                Recorder rec;
                Run(sim, 1.0f, [&](float) {
                    PlayerControls c;
                    c.aim    = true;
                    c.crouch = crouch != 0;
                    return c;
                }, &rec);
                // One shot: where does it land relative to the crosshair point?
                float     impactMiss = -1.0f, blockedAt = -1.0f;
                glm::vec3 aimPoint   = sim.AimPoint();
                Run(sim, 0.4f, [&](float t) {
                    PlayerControls c;
                    c.aim    = true;
                    c.crouch = crouch != 0;
                    c.fire   = t < 0.1f;
                    return c;
                }, nullptr, [&](float) {
                    for (const auto& e : sim.Events()) {
                        if (e.type != SimEvent::Shot || impactMiss >= 0.0f) continue;
                        // Where the bullet ended up, as the player sees it: the angle off the
                        // centre of the screen. One stopped well short of the crosshair's point
                        // (the spread dipped it into a low wall the camera sees over: the muzzle
                        // is under the eye) is judged where it would have landed at the aimed
                        // distance; this is about the aim, the cover is reported apart.
                        glm::vec3   end = e.b;
                        const float aimDist = glm::distance(aimPoint, e.a), went = glm::distance(e.b, e.a);
                        if (went < aimDist - 1.5f) {
                            end       = e.a + SafeNormalize(e.b - e.a, sim.Camera().Forward()) * aimDist;
                            blockedAt = went;
                        }
                        glm::vec3 seen = SafeNormalize(end - sim.Camera().Position(), sim.Camera().Forward());
                        impactMiss     = Degrees(std::acos(std::clamp(glm::dot(seen, sim.Camera().Forward()), -1.0f, 1.0f)));
                    }
                });
                float dist      = glm::distance(aimPoint, p.Debug().muzzleWorld);
                float barrelDeg = rec.aimMiss.Pct(0.95f);
                r.Max("barrel off its aim line p95", barrelDeg, 1.5f, "deg");
                r.Max("aim error p95", rec.aimError.Pct(0.95f), 2.0f, "deg");
                r.True("fired", impactMiss >= 0.0f);
                // One-handed long guns scatter more. Very close targets are judged in centimetres:
                // a few of them are many degrees from a camera two metres away.
                bool  unbraced = l == Loadout::RifleCan;
                float limit    = unbraced ? 3.2f : 1.6f;
                if (impactMiss >= 0.0f && dist < 3.0f) limit = std::max(limit, Degrees(std::atan2(0.12f, std::max(dist, 0.3f))));
                if (impactMiss >= 0.0f) r.Max("bullet off the crosshair", impactMiss, limit, "deg");
                r.Max("facing off the camera", Degrees(std::abs(AngleDiff(p.Yaw(), sim.Camera().Yaw()))), 6.0f, "deg");
                r.Max("turn pose accel p99", turn.poseAccel.Pct(0.99f), 2600.0f, "rad/s2");
                r.Max("weapon grip to palm max", std::max(rec.gripError.Max(), turn.gripError.Max()), 0.02f, "m");
                if (!rec.roll.Empty()) r.Max("sights roll p95", rec.roll.Pct(0.95f), 16.0f, "deg");
                r.True("no NaN", rec.nanFrames + turn.nanFrames == 0);
                char line[160];
                std::snprintf(line, sizeof(line), "barrel %.2fdeg  aim95 %.2fdeg  bullet %.2fdeg (target %.0fm)  roll %.0fdeg%s", barrelDeg, rec.aimError.Pct(0.95f), impactMiss, dist,
                              rec.roll.Pct(0.95f), blockedAt >= 0.0f ? ("  stopped by cover at " + std::to_string(static_cast<int>(blockedAt + 0.5f)) + "m").c_str() : "");
                r.Summary(line);
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// The shot itself: a kick that is visible, bounded, and gone in a moment.
void Recoil(Simulation& sim, Report& r) {
    r.quiet = true;
    for (Loadout l : {Loadout::Pistol, Loadout::Rifle, Loadout::RifleCan}) {
        r.prefix = std::string(Name(l)) + " single shot";
        if (!Setup(sim, l, "spawn")) {
            r.True("loadout set up", false);
            continue;
        }
        Character& p = sim.Player();
        Run(sim, 1.2f, [](float) {
            PlayerControls c;
            c.aim = true;
            return c;
        });
        const auto& map  = p.Skel().Map();
        glm::vec3   rest = p.PalmWorld(kRight);
        float       peak = 0.0f, back = 0.0f, chestKick = 0.0f, settled = -1.0f;
        glm::quat   chest0 = p.Globals()[map.chest].rot;
        int         shots0 = static_cast<int>(p.ShotsFired());
        Recorder    rec;
        Run(sim, 1.0f, [](float t) {
            PlayerControls c;
            c.aim  = true;
            c.fire = t < 0.06f;
            return c;
        }, &rec, [&](float t) {
            peak      = std::max(peak, p.Metrics().recoil);
            back      = std::max(back, glm::dot(rest - p.PalmWorld(kRight), p.Forward()));
            chestKick = std::max(chestKick, glm::length(QuatToScaledAxis(p.Globals()[map.chest].rot * glm::conjugate(chest0))));
            if (settled < 0.0f && t > 0.12f && p.Metrics().recoil < 0.004f && glm::distance(rest, p.PalmWorld(kRight)) < 0.008f) settled = t;
        });
        const WeaponDef& w     = sim.Props()[p.WeaponProp(p.Equipped())].def.weapon;
        bool             oneHanded = l == Loadout::RifleCan;
        r.True("one shot", static_cast<int>(p.ShotsFired()) - shots0 == 1);
        r.Min("muzzle climb peak", peak, w.recoilKick * 0.35f, "rad");
        r.Max("muzzle climb peak (bounded)", peak, w.recoilKick * (oneHanded ? 4.5f : 2.5f), "rad");
        r.Min("hand pushed back", back, 0.006f, "m");
        r.Max("hand pushed back (bounded)", back, 0.09f, "m");
        r.Min("shoulders rocked", chestKick, 0.004f, "rad");
        r.Max("recovered within", settled < 0.0f ? 9.0f : settled, 0.6f, "s");
        r.Max("grip error max", rec.gripError.Max(), 0.02f, "m");
        r.Max("pose accel max", rec.poseAccel.Max(), 9000.0f, "rad/s2");
        char line[160];
        std::snprintf(line, sizeof(line), "climb %.3frad  hand back %.3fm  chest %.3frad  recovered %.2fs", peak, back, chestKick, settled);
        r.Summary(line);
    }
    // Sustained automatic fire: the climb must level off, not run away.
    r.prefix = "rifle 2 s burst";
    if (Setup(sim, Loadout::Rifle, "spawn")) {
        Character& p = sim.Player();
        Run(sim, 1.2f, [](float) {
            PlayerControls c;
            c.aim = true;
            return c;
        });
        Recorder rec;
        int      shots0 = static_cast<int>(p.ShotsFired());
        Run(sim, 2.0f, [](float) {
            PlayerControls c;
            c.aim = c.fire = true;
            return c;
        }, &rec);
        r.Min("shots in 2 s", static_cast<float>(static_cast<int>(p.ShotsFired()) - shots0), 16.0f);
        r.Max("muzzle climb max", rec.recoil.Max(), 0.16f, "rad");
        r.Max("grip error max", rec.gripError.Max(), 0.02f, "m");
        r.Max("support hand off the weapon p95", rec.supportError.Pct(0.95f), 0.05f, "m");
        r.True("no NaN", rec.nanFrames == 0);
        char line[120];
        std::snprintf(line, sizeof(line), "shots %d  climb max %.3frad  support95 %.3fm", static_cast<int>(p.ShotsFired()) - shots0, rec.recoil.Max(), rec.supportError.Pct(0.95f));
        r.Summary(line);
    }
}

// ---------------------------------------------------------------------------------------------
// A weapon must never poke through a wall: it is pulled in as the wall gets close.
void WallRetract(Simulation& sim, Report& r) {
    r.quiet = true;
    const float wallZ = -9.75f;  // face of the cover wall in the obstacle station, looking down -Z at it
    for (Loadout l : {Loadout::Pistol, Loadout::Rifle, Loadout::RifleCan}) {
        if (!Setup(sim, l, "spawn")) {
            r.prefix = Name(l);
            r.True("loadout set up", false);
            continue;
        }
        Character& p = sim.Player();
        for (float d : {3.0f, 1.5f, 1.0f, 0.75f, 0.55f, 0.40f}) {
            char label[64];
            std::snprintf(label, sizeof(label), "%s %.2f m from the wall", Name(l), d);
            r.prefix = label;
            sim.TeleportPlayer({4.8f, 0.0f, wallZ + d}, kPi);
            Recorder rec;
            int      shots0 = static_cast<int>(p.ShotsFired());
            Run(sim, 0.8f, [](float) {
                PlayerControls c;
                c.aim = true;
                return c;
            });
            Run(sim, 1.2f, [](float t) {
                PlayerControls c;
                c.aim  = true;
                c.fire = std::fmod(t, 0.3f) < 0.1f;
                return c;
            }, &rec);
            int shots = static_cast<int>(p.ShotsFired()) - shots0;
            r.Max("barrel inside the wall max", rec.muzzleInWall.Max(), 0.015f, "m");
            r.Max("grip error max", rec.gripError.Max(), 0.02f, "m");
            r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
            if (d >= 1.5f) {
                r.Max("weapon pulled in (must be free)", rec.wallBlock.Max(), 0.02f);
                r.Min("can shoot", static_cast<float>(shots), 1.0f);
                r.Max("aim error p95", rec.aimError.Pct(0.95f), 3.0f, "deg");
            }
            if (d <= 0.40f) r.Min("weapon pulled in", rec.wallBlock.Pct(0.5f), 0.5f);
            char line[160];
            std::snprintf(line, sizeof(line), "pulled in %.2f  barrel in wall %.3fm  shots %d  accel99 %4.0f", rec.wallBlock.Pct(0.5f), rec.muzzleInWall.Max(), shots,
                          rec.poseAccel.Pct(0.99f));
            r.Summary(line);
        }
        // Walk into the wall with the weapon up, then back away: no poke-through on the way in,
        // and the aim comes back on the way out.
        // The same, unaimed: the hold itself points ahead.
        {
            r.prefix = std::string(Name(l)) + " walking into the wall unaimed";
            sim.TeleportPlayer({4.8f, 0.0f, wallZ + 3.0f}, kPi);
            Recorder hip;
            Run(sim, 3.0f, [](float) {
                PlayerControls c = Move(1.0f);
                c.walk           = true;
                return c;
            }, &hip);
            r.Max("barrel inside the wall max", hip.muzzleInWall.Max(), 0.03f, "m");
            r.Max("pose accel p99", hip.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        }
        r.prefix = std::string(Name(l)) + " walking into the wall";
        sim.TeleportPlayer({4.8f, 0.0f, wallZ + 3.0f}, kPi);
        Recorder in, out;
        Run(sim, 3.0f, [](float) {
            PlayerControls c = Move(1.0f);
            c.aim            = true;
            return c;
        }, &in);
        r.Max("barrel inside the wall max", in.muzzleInWall.Max(), 0.03f, "m");
        r.Min("pulled in at the wall", p.Metrics().wallBlock, 0.4f);
        r.Max("pose accel p99", in.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        Run(sim, 2.0f, [](float) {
            PlayerControls c = Move(-1.0f);
            c.aim            = true;
            return c;
        }, &out);
        Recorder after;
        Run(sim, 0.8f, [](float) {
            PlayerControls c;
            c.aim = true;
            return c;
        }, &after);
        r.Max("free again after backing off", p.Metrics().wallBlock, 0.02f);
        r.Max("aim error after backing off p95", after.aimError.Pct(0.95f), 3.0f, "deg");
        // Back to the wall, half a metre from it, the weapon in the hand and not aimed, and the
        // camera turned to look at the wall: the wall is behind the weapon, and none of its business.
        {
            r.prefix = std::string(Name(l)) + " back to the wall";
            sim.TeleportPlayer({4.8f, 0.0f, wallZ + 0.55f}, 0.0f);
            Run(sim, 0.6f, [&](float) {
                sim.Camera().SetAngles(kPi, 0.0f);
                return PlayerControls{};
            });
            Recorder turned;
            float    up = -1.0f, swing = 0.0f;
            Run(sim, 1.2f, [&](float) {
                sim.Camera().SetAngles(kPi, 0.0f);
                return PlayerControls{};
            }, &turned, [&](float) {
                up    = std::max(up, p.Debug().muzzleDirWorld.y);
                swing = std::max(swing, p.Debug().wallLift);
            });
            r.Min("it stands with its back to the wall (facing away from it)", p.Forward().z, 0.7f);
            r.Max("looking at the wall behind it, not aiming: weapon pulled in", turned.wallBlock.Max(), 0.05f);
            r.Max("... swung up off it", swing, 0.05f, "rad");
            r.Max("... the barrel's up", up, 0.35f);
        }
        char line[160];
        std::snprintf(line, sizeof(line), "in: barrel %.3fm accel99 %4.0f   out: block %.2f aim95 %.1fdeg", in.muzzleInWall.Max(), in.poseAccel.Pct(0.99f),
                      p.Metrics().wallBlock, after.aimError.Pct(0.95f));
        r.Summary(line);
    }
}

// ---------------------------------------------------------------------------------------------
// The cover station: a wall in front, a board 12 m behind it; aim at the board, standing and
// crouched, pistol and rifle. A top the eyes see over is aimed over: the weapon is lifted until
// its line clears it and the rounds go over to the board, none into the wall. Crouched behind one
// only standing clears, the body stands to aim and goes down again after. One higher than the
// eyes: the weapon comes up to high ready (muzzle up), it does not fire, it never goes into the wall.
void OverCover(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Wall {
        const char* name;
        float       height;
    };
    const Wall  walls[] = {{"cover0_5", 0.5f}, {"cover0_75", 0.75f}, {"cover1", 1.0f}, {"cover1_2", 1.2f}, {"cover1_4", 1.4f}, {"cover1_6", 1.6f}, {"cover1_8", 1.8f}, {"cover2_2", 2.2f}};
    const float zFace   = -24.0f;
    for (Loadout l : {Loadout::Pistol, Loadout::Rifle}) {
        for (int crouched = 0; crouched < 2; ++crouched) {
            for (const Wall& w : walls) {
                char label[80];
                std::snprintf(label, sizeof(label), "%s %s %.2f m wall", Name(l), crouched ? "crouched" : "standing", w.height);
                r.prefix = label;
                if (!Setup(sim, l, w.name)) {
                    r.True("loadout set up", false);
                    continue;
                }
                Character&      p      = sim.Player();
                const glm::vec3 mark   = sim.GetLevel().FindMarker(w.name)->pos;
                const glm::vec3 board  = {mark.x, 1.3f, zFace - 12.0f};
                // What a person can do here: aim over what the aimed eyes see over (1.56 m standing,
                // 1.11 m crouched, the cheek down to the sights), the weapon lifted as far as its
                // underside needs; crouched behind what only the standing eyes see over, stand.
                const bool overStanding = w.height <= 1.45f, overCrouched = w.height <= 1.05f;
                const bool over         = overStanding;  // crouched too: standing up when it must
                const bool mustRise     = crouched && !overCrouched && overStanding;
                auto       aimAt        = [&](bool fire, bool aim) {
                    const glm::vec3 d = board - sim.Camera().Position();
                    sim.Camera().SetAngles(YawOf(d), std::atan2(d.y, glm::length(Flatten(d))));
                    PlayerControls c;
                    c.crouch = crouched == 1;
                    c.aim    = aim;
                    c.fire   = fire;
                    return c;
                };
                Run(sim, 0.8f, [&](float) { return aimAt(false, false); });  // settle (and crouch)
                Recorder rec, firing;  // firing: from when it starts to fire
                Stat     barrelOff;    // deg between the barrel (as posed) and the line from the muzzle to the board
                int      shots = 0, intoWall = 0, toBoard = 0;
                float    muzzleOverTop = 9.0f, muzzleUp = 0.0f, stoodFor = 0.0f, liftMax = 0.0f;
                int      ticks = 0;
                // How long the weapon takes to be where it is going, from the moment the aim is asked
                // for: on the board over the top (for three ticks running), or up at high ready.
                float    onLineAt = -1.0f, readyAt = -1.0f;
                int      onLineFor = 0;
                Run(sim, 2.4f, [&](float t) { return aimAt(t > 1.0f && std::fmod(t, 0.35f) < 0.1f, true); }, &rec, [&](float t) {
                    {
                        const glm::vec3 muzzle = p.Debug().muzzleWorld;
                        const float     off    = Degrees(std::acos(std::clamp(glm::dot(p.Debug().muzzleDirWorld, SafeNormalize(board - muzzle, kFwd)), -1.0f, 1.0f)));
                        onLineFor = off < 4.0f && muzzle.y > w.height + 0.01f && p.Metrics().wallBlock < 0.1f ? onLineFor + 1 : 0;
                        if (onLineAt < 0.0f && onLineFor >= 3) onLineAt = t;
                        if (readyAt < 0.0f && p.Debug().muzzleDirWorld.y > 0.3f && p.Metrics().wallBlock > 0.5f) readyAt = t;
                    }
                    if (t > 1.0f) firing.Sample(p);
                    if (t > 1.0f && p.Metrics().recoil < 0.003f) {  // between the kicks of the shots (the flip is the shot's, not the hold's)
                        // The line up to the board, raised by the recoil's climb (meant: the round has left).
                        const glm::vec3 to = SafeNormalize(SafeNormalize(board - p.Debug().muzzleWorld, kFwd) + kUp * std::tan(std::min(p.Metrics().recoil, 0.5f)), kFwd);
                        barrelOff.Add(Degrees(std::acos(std::clamp(glm::dot(p.Debug().muzzleDirWorld, to), -1.0f, 1.0f))));
                    }
                    for (const auto& e : sim.Events()) {
                        if (e.type != SimEvent::Shot) continue;
                        ++shots;
                        if (e.b.z > zFace - 0.4f) ++intoWall;
                        if (e.b.z < zFace - 11.0f) ++toBoard;
                        muzzleOverTop = std::min(muzzleOverTop, e.a.y - w.height);
                    }
                    if (t > 1.0f) {
                        ++ticks;
                        muzzleUp += p.Debug().muzzleDirWorld.y;
                        stoodFor += p.Crouched() ? 0.0f : 1.0f;
                        liftMax = std::max(liftMax, p.Metrics().coverLift);
                    }
                });
                muzzleUp /= std::max(ticks, 1);
                stoodFor /= std::max(ticks, 1);
                r.Max("barrel inside the wall max", rec.muzzleInWall.Max(), 0.015f, "m");
                r.Max("grip error max", rec.gripError.Max(), 0.02f, "m");
                r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
                r.True("no NaN", rec.nanFrames == 0);
                if (over) {
                    r.Min("fires over it", static_cast<float>(shots), 3.0f, "shots");
                    r.Max("rounds into the wall", static_cast<float>(intoWall), 0.0f, "");
                    r.Min("rounds over to the board", shots > 0 ? static_cast<float>(toBoard) / static_cast<float>(shots) : 0.0f, 0.9f, "of shots");
                    r.Min("muzzle above the top as it fires", muzzleOverTop, 0.02f, "m");
                    r.Max("weapon held off it (pulled in p50)", rec.wallBlock.Pct(0.5f), 0.1f);
                    r.Max("aim error p95, firing", firing.aimError.Pct(0.95f), 3.0f, "deg");
                    // The barrel as it is, every correction on it: on the board, not tipped up over the top.
                    r.Max("barrel off the board p95, firing", barrelOff.Pct(0.95f), 3.0f, "deg");
                    // (0.62 to 0.88 s, when the corrections for a top were on slow springs and the aim
                    // itself came up at half its pace beside one.)
                    r.Max("on the board over the top after", onLineAt < 0.0f ? 9.0f : onLineAt, mustRise ? 0.7f : 0.4f, "s");
                } else {
                    r.Max("up at high ready after", readyAt < 0.0f ? 9.0f : readyAt, 0.3f, "s");
                    r.Max("does not fire into it", static_cast<float>(shots), 0.0f, "shots");
                    r.Min("high ready: muzzle up (mean of the barrel's up)", muzzleUp, 0.35f, "");
                    r.Min("pulled in p50", rec.wallBlock.Pct(0.5f), 0.5f);
                }
                // Aim let go: the corrections let go of the weapon, and it is as it is carried.
                float freeAfter = -1.0f;
                if (!crouched) {
                    Run(sim, 1.5f, [&](float) { return aimAt(false, false); }, nullptr, [&](float t) {
                        if (freeAfter < 0.0f && p.Debug().wallPull < 0.01f && p.Metrics().coverLift < 0.01f && !p.Aiming()) freeAfter = t;
                    });
                    r.Info("let go: the weapon free of the wall's corrections after", freeAfter < 0.0f ? 9.0f : freeAfter, "s");
                }
                if (crouched) {
                    if (mustRise) r.Min("stood up to aim over it", stoodFor, 0.8f, "of the time");
                    else r.Max("stayed crouched", stoodFor, 0.05f, "of the time");
                    // Aim let go: down again.
                    float downAfter = -1.0f;
                    Run(sim, 1.5f, [&](float) { return aimAt(false, false); }, nullptr, [&](float t) {
                        if (downAfter < 0.0f && p.Crouched()) downAfter = t;
                    });
                    r.Max("crouched again after the aim", downAfter < 0.0f ? 9.0f : downAfter, 1.0f, "s");
                }
                char line[300];
                std::snprintf(line, sizeof(line), "%d shots (%d wall, %d board) | muzzle %+.2f m over the top | lift %.2f m | block %.2f | up %.2f | barrel off %.1f deg | in wall %.3f m | stood %.0f%%",
                              shots, intoWall, toBoard, muzzleOverTop > 8.0f ? 0.0f : muzzleOverTop, liftMax, rec.wallBlock.Pct(0.5f), muzzleUp, barrelOff.Pct(0.95f),
                              rec.muzzleInWall.Max(), stoodFor * 100.0f);
                r.Summary(line);
                std::snprintf(line, sizeof(line), "times: on the board %.2f s | high ready %.2f s | free after letting go %.2f s", onLineAt, readyAt, freeAfter);
                r.Summary(line);
            }
        }
    }
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> MatrixScenarios() {
    return {
        {"matrix_idle", IdleMatrix},
        {"matrix_start_stop_free", StartStopFree},
        {"matrix_start_stop_aiming", StartStopAiming},
        {"matrix_changes_while_moving", ChangesWhileMoving},
        {"weapon_hold", Hold},
        {"weapon_draw_holster", DrawHolster},
        {"weapon_fire_from_low", FireFromLow},
        {"weapon_parts_joined", PartsJoined},
        {"weapon_trigger", TriggerAndFireClip},
        {"weapon_aim_accuracy", AimAccuracy},
        {"weapon_recoil", Recoil},
        {"weapon_wall_retract", WallRetract},
        {"weapon_over_cover", OverCover},
    };
}
