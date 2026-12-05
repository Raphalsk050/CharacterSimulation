// The weapon roster: every model in the hand. A long gun's butt plate goes on the skin of the
// shoulder and the eye comes behind its sights in every stance and aim.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

#include "TestKit.h"
#include "world/WeaponBake.h"

using namespace kit;

namespace {

struct AimCase {
    const char* name;
    bool        crouch;
    float       move, pitchDeg;
};
const AimCase kAimCases[] = {{"stand", false, 0.0f, 0.0f}, {"crouch", true, 0.0f, 0.0f}, {"walk", false, 1.0f, 0.0f}, {"aim up", false, 0.0f, 45.0f}, {"aim down", false, 0.0f, -40.0f}};

// Each long gun, aimed standing, crouched, walking, up and down.
void WeaponShoulder(Simulation& sim, Report& r) {
    r.quiet = true;
    for (WeaponModel model : Weapons::All()) {
        if (PropLibrary::Weapon(model).weapon.kind != WeaponKind::Rifle) continue;
        for (const AimCase& ac : kAimCases) {
            r.prefix = std::string(Weapons::Id(model)) + " " + ac.name;
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Run(sim, 0.3f, nullptr);
            Character& p = sim.Player();
            sim.GiveWeapon(p, model, true);
            Run(sim, 1.2f, nullptr);
            auto script = [&](float t) {
                PlayerControls k = Move(ac.move);
                k.walk           = true;
                k.aim            = true;
                k.crouch         = ac.crouch;
                k.lookPitch      = t < 0.5f ? Radians(ac.pitchDeg * 2.0f) * kDt : 0.0f;
                return k;
            };
            Run(sim, 0.8f, script);
            Recorder rec;
            Run(sim, 0.8f, [&](float t) { return script(t + 0.8f); }, &rec);
            r.True("shouldered", !rec.stockGap.Empty());
            if (rec.stockGap.Empty()) continue;
            const float steady = static_cast<float>(rec.stockGap.v.size());
            r.Max("butt plate with no shoulder behind it", static_cast<float>(rec.plateOff) / steady, 0.1f, "of ticks");
            if (!rec.plateGap.Empty()) {
                r.Max("butt plate off the shoulder p95", rec.plateGap.Pct(0.95f), 0.012f, "m");
                r.Max("butt plate into the shoulder p95", rec.plateIn.Pct(0.95f), 0.025f, "m");
            }
            r.Max("eye off the sight line p95", rec.eyeOffSight.Pct(0.95f), 0.04f, "m");
            char line[200];
            std::snprintf(line, sizeof(line), "plate off skin %4.1f mm, deepest %4.1f mm | eye off sights %4.1f cm", rec.plateGap.Empty() ? -1.0f : rec.plateGap.Pct(0.5f) * 1000.0f,
                          rec.plateIn.Empty() ? -1.0f : rec.plateIn.Pct(0.95f) * 1000.0f, rec.eyeOffSight.Pct(0.95f) * 100.0f);
            r.Summary(line);
        }
    }
    r.prefix.clear();
}

// --- Reloading -------------------------------------------------------------------------------------
int ShotsThisTick(Simulation& sim) {
    int n = 0;
    for (const auto& e : sim.Events()) n += e.type == SimEvent::Shot ? 1 : 0;
    return n;
}
int MagazinesLying(Simulation& sim) {
    int n = 0;
    for (const auto& d : sim.DebrisList()) n += d.casing ? 0 : 1;
    return n;
}

// Each model, aimed: the last round goes, the slide stays back (where it does), the reload follows
// by itself; the old magazine comes out (and falls, or goes in the hand), the new one goes from the
// palm into the well, the rounds are counted right, the slide is home again and it fires. Then the
// refusals: a full magazine, no spare rounds (a pull only clicks), and a reload with rounds left.
void WeaponReload(Simulation& sim, Report& r) {
    r.quiet = true;
    for (WeaponModel model : Weapons::All()) {
        r.prefix               = Weapons::Id(model);
        const PropDef         def  = PropLibrary::Weapon(model);
        const ReloadTimeline& line = Weapons::Reload(model);
        const WeaponLook&     look = Weapons::Look(model);
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        Character& p   = sim.Player();
        const int  idx = sim.GiveWeapon(p, model, true);
        Run(sim, 1.2f, nullptr);
        Prop& prop = sim.Props()[static_cast<size_t>(idx)];
        r.True("in hand", p.Equipped() == def.weapon.kind && p.WeaponProp(def.weapon.kind) == idx);
        prop.ammo         = 1;
        const int reserve0 = prop.reserve;
        auto      aim      = [](bool fire) {
            PlayerControls c;
            c.aim  = true;
            c.fire = fire;
            return c;
        };
        Run(sim, 0.8f, [&](float) { return aim(false); });
        // The last round.
        int shots = 0;
        Run(sim, 0.12f, [&](float t) { return aim(t < 0.05f); }, nullptr, [&](float) { shots += ShotsThisTick(sim); });
        r.Max("shots from the last round", static_cast<float>(std::abs(shots - std::max(1, def.weapon.pellets))), 0.0f, "off");
        r.Max("rounds left", static_cast<float>(prop.ammo), 0.0f, "");
        if (look.lockBack) r.Min("slide held back on the empty magazine", prop.anim.slide, 0.95f, "");
        // The reload follows by itself. Watched from the last round on: the old magazine comes out
        // a quarter of a second into the clip, so a watch started later missed it.
        const int magsBefore  = MagazinesLying(sim);
        float     startsAfter = -1.0f;
        float     outAt = -1.0f, inAt = -1.0f, endAt = -1.0f, pushGap = -1.0f, pushSpeed = 0.0f;
        bool      fellOut = false, slideWorked = false;
        glm::vec3 magPrev{0.0f};
        bool      magPrevKnown = false;
        Run(sim, 4.6f, [&](float) { return aim(false); }, nullptr, [&](float t) {
            if (startsAfter < 0.0f && p.Reloading()) startsAfter = t;
            if (startsAfter < 0.0f) return;
            t -= startsAfter;  // s into the reload
            const float ct = p.ReloadClipTime();
            if (outAt < 0.0f && !prop.anim.magInWeapon) outAt = ct;
            if (inAt < 0.0f && outAt >= 0.0f && prop.anim.magInWeapon) inAt = ct >= 0.0f ? ct : line.magIn;
            if (!fellOut && MagazinesLying(sim) > magsBefore) fellOut = true;
            if (prop.anim.slide > 0.5f && ct > line.rackFrom - 0.05f) slideWorked = true;
            const Xform weapon = sim.Physics().GetPose(prop.body);
            if (prop.anim.magInHand && ct >= line.magIn - 0.14f) {
                // The new magazine in the last of its way, carried by the palm.
                if (pushGap < 0.0f) pushGap = glm::distance(prop.anim.magWorld.pos, weapon.pos);
                if (magPrevKnown) pushSpeed = std::max(pushSpeed, glm::length((prop.anim.magWorld.pos - weapon.pos) - magPrev) / kDt);
                magPrev      = prop.anim.magWorld.pos - weapon.pos;
                magPrevKnown = true;
            }
            if (endAt < 0.0f && !p.Reloading()) endAt = t;
        });
        r.True("the reload starts by itself", startsAfter >= 0.0f);
        if (startsAfter < 0.0f) continue;
        r.Max("... after the last round", startsAfter, 0.5f, "s");
        r.True("the old magazine comes out", outAt >= 0.0f);
        r.Max("... when the clip has it out", std::abs(outAt - line.magOut), 0.05f, "s");
        if (look.dropFree) r.True("... and falls free", fellOut);
        else r.True("... and the hand lets it go", fellOut);
        r.True("the new one goes in", inAt >= 0.0f);
        r.True("the reload ends", endAt >= 0.0f);
        r.Max("... within", endAt, 3.2f, "s");
        // The new magazine stays in the hand: the hand takes it to the well (the clip's hand does,
        // about the weapon in hand), it does not fly there on its own.
        r.Max("new magazine off its seat as the palm gets there", p.ReloadSeatGap() < 0.0f ? 9.0f : p.ReloadSeatGap(), 0.015f, "m");
        r.Max("new magazine ever off the palm holding it", p.ReloadSlip(), 0.015f, "m");
        r.Max("rounds after the reload off what it holds", static_cast<float>(std::abs(prop.ammo - std::min(def.weapon.magazine, reserve0))), 0.0f, "");
        r.Max("spare rounds off the count", static_cast<float>(std::abs(prop.reserve - (reserve0 - prop.ammo))), 0.0f, "");
        r.True("the slide was worked", slideWorked);
        r.Max("slide home after the reload", prop.anim.slide, 0.05f, "");
        r.True("magazine in the weapon after", prop.anim.magInWeapon && !prop.anim.magInHand);
        shots = 0;
        Run(sim, 0.12f, [&](float t) { return aim(t < 0.05f); }, nullptr, [&](float) { shots += ShotsThisTick(sim); });
        r.Min("it fires after the reload", static_cast<float>(shots), 1.0f, "shots");
        char line1[220];
        std::snprintf(line1, sizeof(line1), "reload %.2f s (starts %.2f s after the last round) | seat %4.1f mm, in hand within %4.1f mm | hand %4.1f cm off 0.14 s before, %.2f m/s in | %d + %d rounds",
                      endAt, startsAfter, p.ReloadSeatGap() * 1000.0f, p.ReloadSlip() * 1000.0f, pushGap * 100.0f, pushSpeed, prop.ammo, prop.reserve);
        r.Summary(line1);

        // Refusals. Full: nothing happens.
        Run(sim, 0.5f, [&](float) { return aim(false); });
        prop.ammo = def.weapon.magazine;
        PlayerControls reload = aim(false);
        reload.reload         = true;
        sim.Step(reload, kDt);
        Run(sim, 0.2f, [&](float) { return aim(false); });
        r.True("no reload with a full magazine", !p.Reloading());
        // Rounds left: the rest goes back to the spare ones and a full magazine comes in.
        prop.ammo          = def.weapon.magazine / 3;
        prop.reserve       = def.weapon.magazine * 2;
        const int total    = prop.ammo + prop.reserve;
        sim.Step(reload, kDt);
        r.True("a reload with rounds left", p.Reloading());
        Run(sim, 4.0f, [&](float) { return aim(false); });
        r.Max("... full after it", static_cast<float>(def.weapon.magazine - prop.ammo), 0.0f, "");
        r.Max("... no round lost or made", static_cast<float>(std::abs(prop.ammo + prop.reserve - total)), 0.0f, "");
        // Nothing to spare: no reload, and a pull only clicks.
        prop.ammo    = 0;
        prop.reserve = 0;
        sim.Step(reload, kDt);
        r.True("no reload without spare rounds", !p.Reloading());
        shots = 0;
        Run(sim, 0.3f, [&](float t) { return aim(t < 0.05f); }, nullptr, [&](float) { shots += ShotsThisTick(sim); });
        r.Max("shots from an empty weapon", static_cast<float>(shots), 0.0f, "");
        r.True("still empty and not reloading", prop.ammo == 0 && !p.Reloading());
    }
    r.prefix.clear();
}

// --- The weapon menu ---------------------------------------------------------------------------
// Every model taken out from the one before (pistol to pistol, pistol to rifle, rifle to rifle...):
// it comes to the hand and fires; then each again, with the rounds it was put away with.
void WeaponMenu(Simulation& sim, Report& r) {
    r.quiet = true;
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Run(sim, 0.3f, nullptr);
    Character& p    = sim.Player();
    auto       pick = [&](WeaponModel m) {
        PlayerControls c;
        c.pickWeapon = static_cast<int>(m);
        sim.Step(c, kDt);
    };
    auto readyAfter = [&](WeaponModel m) {
        float ready = -1.0f;
        Run(sim, 2.5f, nullptr, nullptr, [&](float t) {
            if (ready < 0.0f && p.EquippedModel() == m && p.Equipped() != WeaponKind::None && !p.Drawing()) ready = t;
        });
        return ready;
    };
    auto fireOne = [&]() {
        PlayerControls a;
        a.aim = true;
        Run(sim, 0.8f, [&](float) { return a; });
        int shots = 0;
        Run(sim, 0.12f, [&](float t) {
            PlayerControls f = a;
            f.fire           = t < 0.05f;
            return f;
        }, nullptr, [&](float) { shots += ShotsThisTick(sim); });
        Run(sim, 0.3f, [&](float) { return a; });
        return shots;
    };
    WeaponModel prev = WeaponModel::None;
    for (WeaponModel m : Weapons::All()) {
        r.prefix          = std::string(Weapons::Id(prev)) + " -> " + Weapons::Id(m);
        const float ready = (pick(m), readyAfter(m));
        r.True("in hand", ready >= 0.0f);
        if (ready < 0.0f) continue;
        r.Max("ready after", ready, 2.0f, "s");
        const int before = p.Ammo();
        r.Min("fires", static_cast<float>(fireOne()), 1.0f, "shots");
        r.Max("one round gone", static_cast<float>(std::abs(before - 1 - p.Ammo())), 0.0f, "");
        prev = m;
    }
    for (WeaponModel m : Weapons::All()) {
        r.prefix = std::string("back to ") + Weapons::Id(m);
        pick(m);
        r.True("in hand", readyAfter(m) >= 0.0f);
        r.Max("rounds as it was put away", static_cast<float>(std::abs(p.Ammo() - (PropLibrary::Weapon(m).weapon.magazine - 1))), 0.0f, "");
        int reserve = -1;
        r.Max("the menu shows them", static_cast<float>(std::abs(sim.RoundsOf(p, m, &reserve) - p.Ammo())), 0.0f, "");
    }
    r.prefix = "unarmed";
    pick(WeaponModel::None);
    Run(sim, 1.5f, nullptr);
    r.True("put away", p.Equipped() == WeaponKind::None);
    r.prefix.clear();
}

// --- The weapon models ---------------------------------------------------------------------------
struct BakeCheck {
    WeaponBake::Status status    = WeaponBake::Missing;
    size_t             triangles = 0;
    std::string        missing;            // bones, pieces and texture files the game needs and the bake lacks
    float              flipped   = 0.0f;   // fraction of triangles whose corner normals face away from them
};

BakeCheck CheckBake(WeaponModel model) {
    BakeCheck        c;
    const WeaponBake bake = WeaponBakes::Load(model);
    c.status              = bake.status;
    c.triangles           = bake.Triangles();
    if (bake.status != WeaponBake::Fresh && bake.status != WeaponBake::Stale) return c;
    const PropDef&    def  = PropLibrary::Weapon(model);
    const WeaponLook& look = Weapons::Look(model);
    auto              lack = [&](const std::string& what) { c.missing += (c.missing.empty() ? "" : ", ") + what; };
    std::vector<std::string> bones = {"grip_r", "muzzle"};
    if (def.weapon.kind == WeaponKind::Rifle) bones.insert(bones.end(), {"grip_l", "stock_butt_marker"});
    for (const std::string& b : bones)
        if (!bake.Bone(b)) lack("bone " + b);
    bool has[static_cast<int>(WeaponPiece::Count)] = {};
    for (const WeaponBakeChunk& ch : bake.chunks) has[static_cast<int>(ch.piece)] |= !ch.indices.empty();
    if (!has[static_cast<int>(WeaponPiece::Body)]) lack("body");
    if (!has[static_cast<int>(WeaponPiece::Trigger)]) lack("trigger piece");
    if (!has[static_cast<int>(WeaponPiece::Magazine)]) lack("magazine piece");
    if (look.slideTravel > 0.0f && !has[static_cast<int>(WeaponPiece::Slide)]) lack("slide piece");
    if (look.chargerTravel > 0.0f && !has[static_cast<int>(WeaponPiece::Charger)]) lack("charging handle piece");
    for (const WeaponBakeMaterial& m : bake.materials)
        for (const std::string& f : {m.albedo, m.normal, m.arm})
            if (!f.empty() && !std::filesystem::exists(WeaponBakes::Texture(f))) lack(f);
    if (!look.fitted) lack("its places (not fitted)");
    size_t flipped = 0;
    for (const WeaponBakeChunk& ch : bake.chunks) {
        auto at  = [&](uint32_t i) { return glm::vec3(ch.vertices[i * 8], ch.vertices[i * 8 + 1], ch.vertices[i * 8 + 2]); };
        auto nrm = [&](uint32_t i) { return glm::vec3(ch.vertices[i * 8 + 3], ch.vertices[i * 8 + 4], ch.vertices[i * 8 + 5]); };
        for (size_t t = 0; t + 2 < ch.indices.size(); t += 3) {
            const uint32_t a = ch.indices[t], b = ch.indices[t + 1], d = ch.indices[t + 2];
            if (glm::dot(glm::cross(at(b) - at(a), at(d) - at(a)), nrm(a) + nrm(b) + nrm(d)) < 0.0f) ++flipped;
        }
    }
    c.flipped = c.triangles > 0 ? static_cast<float>(flipped) / static_cast<float>(c.triangles) : 1.0f;
    return c;
}

// Every weapon drawn from its model, baked for the current recipe, with what the game reads off it.
void WeaponBakeCheck(Simulation&, Report& r) {
    r.quiet = true;
    for (WeaponModel model : Weapons::All()) {
        r.prefix          = Weapons::Id(model);
        const BakeCheck c = CheckBake(model);
        r.True("baked for the current recipe", c.status == WeaponBake::Fresh);
        if (c.status != WeaponBake::Fresh) {
            r.Summary((std::string("bake ") + WeaponBakes::StatusName(c.status) + ": run scripts\\bake-weapons.ps1").c_str());
            continue;
        }
        r.True("has every bone, piece and texture the game uses", c.missing.empty());
        r.Max("triangles facing in", c.flipped, 0.005f, "of triangles");
        const PropDef& def = PropLibrary::Weapon(model);
        char           line[260];
        std::snprintf(line, sizeof(line), "%s: %zu triangles, %.2f%% facing in | grip %+.3f %+.3f %+.3f  muzzle %+.3f %+.3f %+.3f  trigger z %+.3f%s%s", Weapons::Source(model), c.triangles,
                      c.flipped * 100.0f, def.grip.x, def.grip.y, def.grip.z, def.weapon.muzzle.x, def.weapon.muzzle.y, def.weapon.muzzle.z, def.weapon.trigger.z, c.missing.empty() ? "" : " | lacks ",
                      c.missing.c_str());
        r.Summary(line);
    }
    r.prefix.clear();
}

// Each model in the hand, aimed and fired: the right hand closes round its grip where the model's
// grip_r bone is, the support hand holds a long gun where its grip_l is, the fingers rest on the
// model's own triangles (neither through them nor on air), and the rounds leave from its muzzle.
void WeaponGrips(Simulation& sim, Report& r) {
    r.quiet = true;
    for (WeaponModel model : Weapons::All()) {
        r.prefix               = Weapons::Id(model);
        const WeaponBake& bake = WeaponBakes::Get(model);
        const WeaponBone* R    = bake.Bone("grip_r");
        const WeaponBone* L    = bake.Bone("grip_l");
        r.True("model with a grip_r bone", R != nullptr);
        if (!R) continue;
        const ModelSurface& surface = ModelSurface::Of(model);
        // The field the fingers close on agrees with the model: the handle's middle is inside it,
        // and a point a little off the surface reads as far off as it is.
        {
            const HandField& field = Weapons::Hand(model, false);
            r.True("main hand field made", !field.d.empty());
            if (!field.d.empty()) {
                r.Max("handle's middle inside the hand field", field.Distance(PropLibrary::Weapon(model).grip), -0.004f, "m");
                Stat agree;
                for (int i = 0; i < 400; ++i) {
                    const glm::vec3 q = PropLibrary::Weapon(model).grip + glm::vec3(std::sin(i * 1.7f), std::sin(i * 2.3f + 1.0f), std::sin(i * 3.1f + 2.0f)) * 0.04f;
                    const float     d = surface.Distance(q);
                    if (std::abs(d) < 0.012f) agree.Add(std::abs(field.Distance(q) - d));
                }
                // (On its 3 mm grid a plate thinner than that, a trigger guard, reads a little off.)
                r.Max("hand field off the model's surface median (within 12 mm of it)", agree.Pct(0.5f), 0.0005f, "m");
                r.Max("hand field off the model's surface p95", agree.Pct(0.95f), 0.003f, "m");
            }
        }
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.3f, nullptr);
        Character& p    = sim.Player();
        const int  prop = sim.GiveWeapon(p, model, true);
        Run(sim, 1.4f, nullptr);
        const PropDef& def   = sim.Props()[prop].def;
        const bool     rifle = def.weapon.kind == WeaponKind::Rifle;
        const auto&    m     = p.Rig().Map();
        auto           aim   = [&](float) {
            PlayerControls k;
            k.aim = true;
            return k;
        };
        Run(sim, 1.0f, aim);
        Stat rightOff, leftOff, palmR, palmL, fistOff, inside, padOff;
        Stat   meshAt[3], boxAt[3];  // each joint of the right fingers (root, middle, last), signed: the model's surface and the parts the hand closes on
        Stat   leftTip, palmUp;      // the support fingertips off the surface (signed); the support palm's normal, up
        int    tick = 0;
        Run(sim, 0.8f, aim, nullptr, [&](float) {
            if (tick++ % 4) return;
            const auto&  g   = p.Globals();
            const Xform  w   = sim.Physics().GetPose(sim.Props()[prop].body);
            const Xform  inv = w.Inverse();
            auto         at  = [&](int bone) { return inv.Apply(p.World().Apply(g[bone].pos)); };
            // The right palm (between the wrist and the middle finger's root) on grip_r.
            const glm::vec3 palm = 0.5f * (at(m.hand[kRight]) + at(m.finger[kRight][2][0]));
            palmR.Add(glm::distance(palm, R->pos));
            // The middle, ring and little fingers round the handle: the handle's middle (the grip
            // the game holds) inside them.
            glm::vec3 ring(0.0f);
            int       n = 0;
            for (int f = 2; f < 5; ++f)
                for (int k = 0; k < 3; ++k)
                    if (m.finger[kRight][f][k] >= 0) {
                        const glm::vec3 q = at(m.finger[kRight][f][k]);
                        ring += q, ++n;
                        const float d = surface.Distance(q);
                        rightOff.Add(BoneOffModelGrip(model, q, inv.Apply(p.World().Apply(FingerBoneEnd(p.Rig(), g, kRight, f, k)))));
                        inside.Add(std::max(0.0f, 0.009f - d));
                        float box = 1.0f;
                        for (const WeaponPart& part : PropLibrary::Parts(model)) box = std::min(box, PartDistance(part, q));
                        meshAt[k].Add(d - 0.009f), boxAt[k].Add(box - 0.009f);
                    }
            if (n) fistOff.Add(glm::distance(0.5f * (ring / static_cast<float>(n) + palm), def.grip));
            // The index's last bone on the trigger.
            if (m.finger[kRight][1][2] >= 0) padOff.Add(glm::distance(at(m.finger[kRight][1][2]), def.weapon.trigger));
            if (!rifle || !L) return;
            const glm::vec3 palmLeft = 0.5f * (at(m.hand[kLeft]) + at(m.finger[kLeft][2][0]));
            palmL.Add(glm::distance(palmLeft, L->pos));
            for (int f = 1; f < 5; ++f)
                for (int k = 1; k < 3; ++k)
                    if (m.finger[kLeft][f][k] >= 0) {
                        const float d = surface.Distance(at(m.finger[kLeft][f][k]));
                        leftOff.Add(std::abs(d - 0.009f));
                        inside.Add(std::max(0.0f, 0.009f - d));
                        if (k == 2) leftTip.Add(surface.Distance(inv.Apply(p.World().Apply(FingerBoneEnd(p.Rig(), g, kLeft, f, k)))) - 0.009f);
                    }
            // Which way the support palm faces, in the weapon's frame (+y: up into the handguard).
            const glm::vec3 F = at(m.finger[kLeft][2][0]) - at(m.hand[kLeft]), T = at(m.finger[kLeft][0][0]) - at(m.hand[kLeft]);
            palmUp.Add(glm::normalize(glm::cross(glm::normalize(F), glm::normalize(T - F * glm::dot(T, F) / glm::dot(F, F)))).y);
        });
        // Fire: each round from the muzzle, where it was as the trigger broke (the tick before:
        // by the end of the shot's own tick the recoil has thrown the gun back and up).
        Stat  muzzleOff;
        int   shots  = 0;
        Xform before = sim.Physics().GetPose(sim.Props()[prop].body);
        Run(sim, 1.2f, [&](float t) {
            PlayerControls k = aim(t);
            k.fire           = std::fmod(t, 0.5f) < 0.1f;
            return k;
        }, nullptr, [&](float) {
            for (const SimEvent& e : sim.Events()) {
                if (e.type != SimEvent::Shot || e.character != p.Id()) continue;
                muzzleOff.Add(glm::distance(e.a, before.Apply(def.weapon.muzzle)));
                ++shots;
            }
            before = sim.Physics().GetPose(sim.Props()[prop].body);
        });
        r.True("aimed", !palmR.Empty());
        if (palmR.Empty()) continue;
        r.Max("right palm off grip_r p95", palmR.Pct(0.95f), 0.035f, "m");
        r.Max("handle's middle off the closed fist p95", fistOff.Pct(0.95f), 0.03f, "m");
        r.Max("right fingers off the model's surface median", rightOff.Pct(0.5f), 0.008f, "m");
        r.Max("fingers into the model p95", inside.Pct(0.95f), 0.007f, "m");
        r.Max("index off the trigger p95", padOff.Pct(0.95f), 0.02f, "m");
        if (rifle && L) {
            r.Max("left palm off grip_l p95", palmL.Pct(0.95f), 0.04f, "m");
            r.Max("left fingers off the model's surface median", leftOff.Pct(0.5f), 0.01f, "m");
        }
        r.Min("rounds fired", static_cast<float>(shots), 1.0f, "");
        if (!muzzleOff.Empty()) r.Max("round's start off the muzzle", muzzleOff.Pct(1.0f), 0.01f, "m");
        char line[300];
        std::snprintf(line, sizeof(line), "palm-grip_r %4.1f mm  fist %4.1f mm  fingers R %4.1f mm  in %4.1f mm  index %4.1f mm | palm-grip_l %5.1f mm  fingers L %4.1f mm | %d rounds, %4.1f mm off muzzle",
                      palmR.Pct(0.95f) * 1000.0f, fistOff.Pct(0.95f) * 1000.0f, rightOff.Pct(0.5f) * 1000.0f, inside.Pct(0.95f) * 1000.0f, padOff.Pct(0.95f) * 1000.0f,
                      palmL.Empty() ? -1.0f : palmL.Pct(0.95f) * 1000.0f, leftOff.Empty() ? -1.0f : leftOff.Pct(0.5f) * 1000.0f, shots, muzzleOff.Empty() ? -1.0f : muzzleOff.Pct(1.0f) * 1000.0f);
        r.Summary(line);
        std::snprintf(line, sizeof(line), "right finger joints off the surface (root, middle, last), mm: model %+5.1f %+5.1f %+5.1f  parts %+5.1f %+5.1f %+5.1f | left tips %+5.1f mm, palm up %+.2f",
                      meshAt[0].Mean() * 1000.0f, meshAt[1].Mean() * 1000.0f, meshAt[2].Mean() * 1000.0f, boxAt[0].Mean() * 1000.0f, boxAt[1].Mean() * 1000.0f, boxAt[2].Mean() * 1000.0f,
                      leftTip.Empty() ? 0.0f : leftTip.Mean() * 1000.0f, palmUp.Empty() ? 0.0f : palmUp.Mean());
        r.Summary(line);
    }
    r.prefix.clear();
}

}  // namespace

// loco_tests weapons recipe <dir>   one JSON per model for tools/blender/bake_weapons.py
// loco_tests weapons check          how each bake stands against its recipe
int RunWeaponTools(int argc, char** argv) {
    const std::string what = argc > 2 ? argv[2] : "";
    if (what == "recipe" && argc > 3) {
        const std::filesystem::path dir = argv[3];
        std::filesystem::create_directories(dir);
        for (WeaponModel model : Weapons::All()) {
            const std::filesystem::path path = dir / (std::string(Weapons::Id(model)) + ".json");
            FILE*                       f    = std::fopen(path.string().c_str(), "wb");
            if (!f) {
                std::printf("## FAIL cannot write %s\n", path.string().c_str());
                return 1;
            }
            const std::string json = Weapons::Recipe(model);
            std::fwrite(json.data(), 1, json.size(), f);
            std::fclose(f);
            std::printf("## %-17s hash %08x  %s -> %s\n", Weapons::Id(model), Weapons::RecipeHash(model), Weapons::Source(model), path.string().c_str());
        }
        return 0;
    }
    if (what == "check") {
        int bad = 0;
        for (WeaponModel model : Weapons::All()) {
            const BakeCheck c = CheckBake(model);
            std::printf("## %-17s %-7s %7zu tris  facing in %.2f%%  %s%s (%s)\n", Weapons::Id(model), WeaponBakes::StatusName(c.status), c.triangles, c.flipped * 100.0f,
                        c.missing.empty() ? "" : "lacks ", c.missing.c_str(), WeaponBakes::Path(model).c_str());
            bad += c.status != WeaponBake::Fresh || !c.missing.empty() || c.flipped > 0.005f;
            // What the game reads off it: the solid parts the fingers rest on, in mm.
            const PropDef& def = PropLibrary::Weapon(model);
            std::printf("##   grip %+.1f %+.1f %+.1f  muzzle %+.1f %+.1f %+.1f  trigger %+.1f %+.1f %+.1f  sight %+.1f  foregrip %+.1f %+.1f %+.1f\n", def.grip.x * 1e3f, def.grip.y * 1e3f,
                        def.grip.z * 1e3f, def.weapon.muzzle.x * 1e3f, def.weapon.muzzle.y * 1e3f, def.weapon.muzzle.z * 1e3f, def.weapon.trigger.x * 1e3f, def.weapon.trigger.y * 1e3f,
                        def.weapon.trigger.z * 1e3f, def.weapon.sight * 1e3f, def.weapon.foregrip.x * 1e3f, def.weapon.foregrip.y * 1e3f, def.weapon.foregrip.z * 1e3f);
            for (const WeaponPart& part : PropLibrary::Parts(model))
                std::printf("##   part centre %+6.1f %+6.1f %+6.1f  half %5.1f %5.1f %5.1f  tilt %+5.1f  round %4.1f\n", part.centre.x * 1e3f, part.centre.y * 1e3f, part.centre.z * 1e3f, part.half.x * 1e3f,
                            part.half.y * 1e3f, part.half.z * 1e3f, part.tiltDeg, part.round * 1e3f);
            // The surfaces the fingers close on, and what making them costs (the first time a
            // weapon is held).
            for (int support = 0; support < 2; ++support) {
                const auto       t0    = std::chrono::steady_clock::now();
                const HandField& field = Weapons::Hand(model, support == 1);
                const double     ms    = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                if (field.d.empty()) continue;
                const glm::vec3 at = support ? def.weapon.foregrip : def.grip;
                std::printf("##   %s hand field %dx%dx%d made in %.1f ms; at its %s %+.1f mm\n", support ? "support" : "main", field.count.x, field.count.y, field.count.z, ms,
                            support ? "foregrip" : "grip", field.Distance(at) * 1e3f);
            }
        }
        return bad > 0 ? 1 : 0;
    }
    std::puts("usage: loco_tests weapons recipe <dir> | weapons check");
    return 1;
}

// Let go of the aim button and the weapon comes down at once, shots fired or not. (Each shot kept
// it up 1.1 s after it, so a player who had fired let go and waited.) Fired from the hip, never
// aimed, it stays up at the hip a moment after the last shot, and never goes to the eye.
void AimRelease(Simulation& sim, Report& r) {
    for (WeaponModel model : {WeaponModel::Pistol, WeaponModel::Rifle}) {
        const bool pistol = model == WeaponModel::Pistol;
        r.prefix         = pistol ? "pistol" : "rifle";
        for (int fired = 0; fired < 2; ++fired) {
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Character& p = sim.Player();
            p.tuning.endlessAmmo = true;
            sim.GiveWeapon(p, model, true);
            Run(sim, 1.2f, [&](float) {
                PlayerControls c;
                c.aim = true;
                return c;
            });
            Run(sim, 0.8f, [&](float t) {
                PlayerControls c;
                c.aim  = true;
                c.fire = fired && std::fmod(t, 0.25f) < 0.05f;
                return c;
            });
            float down = -1.0f;
            Run(sim, 1.0f, [&](float) { return PlayerControls{}; }, nullptr, [&](float t) {
                if (down < 0.0f && p.Debug().aimAlpha < 0.1f) down = t;
            });
            std::printf("##   %s, %s: aim let go of, the weapon down after %.2f s\n", pistol ? "pistol" : "rifle", fired ? "after shooting" : "no shot", down);
            r.Max(fired ? "down after aimed shots, aim let go of (s)" : "down, aim let go of (s)", down < 0.0f ? 9.0f : down, 0.3f, "s");
        }
        // From the hip: a moment up after the last shot (the body does not snap the weapon down
        // between rounds).
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        p.tuning.endlessAmmo = true;
        sim.GiveWeapon(p, model, true);
        Run(sim, 1.0f, [&](float) { return PlayerControls{}; });
        Run(sim, 0.6f, [&](float t) {
            PlayerControls c;
            c.fire = std::fmod(t, 0.25f) < 0.05f;
            return c;
        });
        float up = 0.0f, eye = 0.0f, down = -1.0f;
        Run(sim, 1.5f, [&](float) { return PlayerControls{}; }, nullptr, [&](float t) {
            if (p.Debug().hipAlpha > 0.8f) up = t;
            if (down < 0.0f && p.Debug().hipAlpha < 0.1f) down = t;
            eye = std::max(eye, p.Debug().aimAlpha);
        });
        r.Min("from the hip: still up a moment after the last shot (s)", up, 0.3f, "s");
        r.Max("from the hip: down once the moment is over (s)", down < 0.0f ? 9.0f : down, 1.3f, "s");
        r.Max("from the hip: raised to the eye", eye, 0.05f);
        r.prefix.clear();
    }
}

// Fired without aiming, the weapon comes up from the hip, not to the eye: a rifle at the waist,
// turned on the target by the hip hold's own aim offsets; a pistol out in the gun hand alone, the
// other arm left to the body. The rounds still go where the crosshair is (the muzzle on the line
// to it), and the camera does not close in as it does for the sights.
void HipFire(Simulation& sim, Report& r) {
    for (WeaponModel model : {WeaponModel::Pistol, WeaponModel::Rifle}) {
        const bool pistol = model == WeaponModel::Pistol;
        r.prefix          = pistol ? "pistol" : "rifle";
        float aimedMuzzle = 0.0f;  // m above the feet, aimed (to compare with)
        for (int hip = 0; hip < 2; ++hip) {
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Character& p         = sim.Player();
            p.tuning.endlessAmmo = true;
            sim.GiveWeapon(p, model, true);
            Run(sim, 1.2f, [&](float) { return PlayerControls{}; });
            const auto& m      = p.Skel().Map();
            const auto  bindAt = [&](int b) { return p.Skel()[b].bindGlobal.pos; };
            const float armLen = glm::length(bindAt(m.lowerArm[kRight]) - bindAt(m.upperArm[kRight])) + glm::length(bindAt(m.hand[kRight]) - bindAt(m.lowerArm[kRight]));
            const float fov0   = sim.Camera().Fov();
            const float shots0 = p.ShotsFired();
            float       maxAim = 0.0f, minHip = 1.0f, worstErr = 0.0f, muzzle = 0.0f, apart = 9.0f, out = 0.0f, fovOff = 0.0f, cheek = 0.0f;
            int         n      = 0;
            Run(sim, 1.2f, [&](float t) {
                PlayerControls c;
                c.aim  = !hip;
                c.fire = t > 0.2f && std::fmod(t, 0.25f) < 0.05f;
                return c;
            }, nullptr, [&](float t) {
                if (t < 0.6f) return;
                const auto& d = p.Debug();
                maxAim        = std::max(maxAim, d.aimAlpha);
                minHip        = std::min(minHip, d.hipAlpha);
                worstErr      = std::max(worstErr, p.Metrics().aimErrorDeg);
                fovOff        = std::max(fovOff, std::abs(sim.Camera().Fov() - fov0));
                cheek         = std::max(cheek, p.Metrics().cheekNeckDeg);
                muzzle += d.muzzleWorld.y - p.Mover().Feet().y;
                apart = std::min(apart, glm::length(p.PalmWorld(kLeft) - p.PalmWorld(kRight)));
                out += glm::length(p.BoneWorld(m.hand[kRight]).pos - p.BoneWorld(m.upperArm[kRight]).pos) / armLen;
                ++n;
            });
            muzzle /= static_cast<float>(std::max(n, 1));
            out /= static_cast<float>(std::max(n, 1));
            std::printf("##   %s %s: aim %.2f, hip %.2f, muzzle %.2f m up, off the line %.1f deg, palms %.2f m apart, gun hand out %.2f of the arm, camera %.1f deg, %d rounds\n", pistol ? "pistol" : "rifle",
                        hip ? "from the hip" : "aimed", maxAim, minHip, muzzle, worstErr, apart, out, fovOff, static_cast<int>(p.ShotsFired() - shots0));
            if (!hip) {
                aimedMuzzle = muzzle;
                continue;
            }
            r.Max("raised to the eye, fired without aiming", maxAim, 0.05f);
            r.Min("up from the hip while firing", minHip, 0.8f);
            r.Min("rounds fired", p.ShotsFired() - shots0, 3.0f);
            r.Max("muzzle off the line to the target", worstErr, 3.0f, "deg");
            r.Max("camera closed in", fovOff, 0.5f, "deg");
            // (Aimed, the sights are on the eye line. From the hip the head stays up, off the stock,
            // and the weapon is lower: a pistol at the shoulder, a rifle where the hip-fire hold
            // has it, the stock under the arm at the chest, 0.11 m under the aimed line.)
            r.Min("muzzle under where it is aimed", aimedMuzzle - muzzle, 0.08f, "m");
            r.Max("head brought down to the sights", cheek, 1.0f, "deg");
            if (pistol) {
                r.Min("other hand off the pistol (palms apart)", apart, 0.25f, "m");
                r.Min("gun hand out from the shoulder (of the arm's length)", out, 0.8f);
            } else {
                r.Info("palms apart (support hand on the handguard)", apart, "m");
            }
        }
        r.prefix.clear();
    }
    // The pistol from the hip aimed up and down, standing and crouched: the one-handed hold is
    // played at the frame of its sweep for the aim's pitch (ALS's, 68 up to 68 down), and the
    // muzzle is on the line and the arm out at each. (Played by time, the arm went up and down
    // on its own once a second.)
    for (int crouch = 0; crouch < 2; ++crouch) {
        for (float deg : {-30.0f, 25.0f}) {
            char name[64];
            std::snprintf(name, sizeof(name), "pistol from the hip %s, aimed %.0f %s", crouch ? "crouched" : "standing", std::abs(deg), deg < 0.0f ? "down" : "up");
            r.prefix = name;
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Character& p         = sim.Player();
            p.tuning.endlessAmmo = true;
            sim.GiveWeapon(p, WeaponModel::Pistol, true);
            Run(sim, 1.2f, [&](float) {
                PlayerControls c;
                c.crouch = crouch != 0;
                return c;
            });
            const auto& m      = p.Skel().Map();
            const auto  bindAt = [&](int b) { return p.Skel()[b].bindGlobal.pos; };
            const float armLen = glm::length(bindAt(m.lowerArm[kRight]) - bindAt(m.upperArm[kRight])) + glm::length(bindAt(m.hand[kRight]) - bindAt(m.lowerArm[kRight]));
            const float yaw0   = sim.Camera().Yaw();
            float       worstErr = 0.0f, out = 0.0f, minHip = 1.0f, sweepT = -1.0f;
            int         n = 0;
            Run(sim, 1.4f, [&](float t) {
                sim.Camera().SetAngles(yaw0, Radians(deg));
                PlayerControls c;
                c.crouch = crouch != 0;
                c.fire   = t > 0.2f && std::fmod(t, 0.25f) < 0.05f;
                return c;
            }, nullptr, [&](float t) {
                if (t < 0.8f) return;
                worstErr = std::max(worstErr, p.Metrics().aimErrorDeg);
                minHip   = std::min(minHip, p.Debug().hipAlpha);
                sweepT   = p.Debug().hipSweepT;
                out += glm::length(p.BoneWorld(m.hand[kRight]).pos - p.BoneWorld(m.upperArm[kRight]).pos) / armLen;
                ++n;
            });
            out /= static_cast<float>(std::max(n, 1));
            std::printf("##   %s: off the line %.1f deg, gun hand out %.2f of the arm, hip %.2f, sweep at %.2f s\n", name, worstErr, out, minHip, sweepT);
            // (The sweep goes from aiming high at its start to low at its end: aimed down, past its middle.)
            r.True("played at the sweep's frame for the pitch", sweepT >= 0.0f && (deg < 0.0f ? sweepT > 0.6f : sweepT < 0.5f));
            r.Min("up from the hip while firing", minHip, 0.8f);
            r.Max("muzzle off the line to the target", worstErr, 3.0f, "deg");
            r.Min("gun hand out from the shoulder (of the arm's length)", out, 0.8f);
        }
    }
    r.prefix.clear();
}

std::vector<kit::Scenario> WeaponScenarios() {
    return {
        {"aim_release", AimRelease},
        {"hip_fire", HipFire},
        {"weapon_shoulder", WeaponShoulder},
        {"weapon_bakes", WeaponBakeCheck},
        {"weapon_grips", WeaponGrips},
        {"weapon_reload", WeaponReload},
        {"weapon_menu", WeaponMenu},
    };
}
