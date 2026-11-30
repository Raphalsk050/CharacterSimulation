// The weapon roster: every model in the hand. A long gun's butt plate goes on the skin of the
// shoulder and the eye comes behind its sights in every stance and aim.
#include <algorithm>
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

// --- The Blender bakes ---------------------------------------------------------------------------
struct BakeCheck {
    WeaponBake::Status status    = WeaponBake::Missing;
    size_t             triangles = 0;
    int                piecesMissing = 0;  // pieces with shapes in the recipe and no triangles in the bake
    float              boundsOff = 0.0f;   // m, the worst gap between a piece's box in the bake and in the recipe
    float              flipped   = 0.0f;   // fraction of triangles whose corner normals face away from them
};

BakeCheck CheckBake(WeaponModel model) {
    BakeCheck        c;
    const WeaponBake bake = WeaponBakes::Load(model);
    c.status              = bake.status;
    c.triangles           = bake.Triangles();
    if (bake.status != WeaponBake::Fresh) return c;
    constexpr int kPieces = static_cast<int>(WeaponPiece::Count);
    glm::vec3     lo[kPieces], hi[kPieces], blo[kPieces], bhi[kPieces];
    for (int p = 0; p < kPieces; ++p) lo[p] = blo[p] = glm::vec3(1e9f), hi[p] = bhi[p] = glm::vec3(-1e9f);
    for (const WeaponShape& s : Weapons::Look(model).shapes) {
        if (s.cut) continue;
        const int p = static_cast<int>(s.piece);
        if (s.kind == WeaponShape::Block) {
            for (const glm::vec2& q : s.outline) {
                lo[p] = glm::min(lo[p], glm::vec3(s.x - s.halfWidth, q.y, q.x));
                hi[p] = glm::max(hi[p], glm::vec3(s.x + s.halfWidth, q.y, q.x));
            }
        } else {
            const float r = std::max(s.r0, s.r1);
            lo[p]         = glm::min(lo[p], glm::vec3(s.axis.x - r, s.axis.y - r, s.z0));
            hi[p]         = glm::max(hi[p], glm::vec3(s.axis.x + r, s.axis.y + r, s.z1));
        }
    }
    size_t flipped = 0;
    for (const WeaponBakeChunk& ch : bake.chunks) {
        const int p = static_cast<int>(ch.piece);
        auto      at = [&](uint32_t i) { return glm::vec3(ch.vertices[i * 6], ch.vertices[i * 6 + 1], ch.vertices[i * 6 + 2]); };
        auto      nrm = [&](uint32_t i) { return glm::vec3(ch.vertices[i * 6 + 3], ch.vertices[i * 6 + 4], ch.vertices[i * 6 + 5]); };
        for (size_t v = 0; v < ch.vertices.size() / 6; ++v) blo[p] = glm::min(blo[p], at(static_cast<uint32_t>(v))), bhi[p] = glm::max(bhi[p], at(static_cast<uint32_t>(v)));
        for (size_t t = 0; t + 2 < ch.indices.size(); t += 3) {
            const uint32_t a = ch.indices[t], b = ch.indices[t + 1], d = ch.indices[t + 2];
            if (glm::dot(glm::cross(at(b) - at(a), at(d) - at(a)), nrm(a) + nrm(b) + nrm(d)) < 0.0f) ++flipped;
        }
    }
    for (int p = 0; p < kPieces; ++p) {
        if (lo[p].x > hi[p].x) continue;  // nothing of this piece in the recipe
        if (blo[p].x > bhi[p].x) {
            ++c.piecesMissing;
            continue;
        }
        const glm::vec3 d = glm::max(glm::abs(lo[p] - blo[p]), glm::abs(hi[p] - bhi[p]));
        c.boundsOff       = std::max({c.boundsOff, d.x, d.y, d.z});
    }
    c.flipped = c.triangles > 0 ? static_cast<float>(flipped) / static_cast<float>(c.triangles) : 1.0f;
    return c;
}

// Every model drawn from a bake of its current shapes: a stale bake means the shapes changed in
// Weapons.cpp and scripts\bake-weapons.ps1 was not run.
void WeaponBakeCheck(Simulation&, Report& r) {
    r.quiet = true;
    for (WeaponModel model : Weapons::All()) {
        r.prefix          = Weapons::Id(model);
        const BakeCheck c = CheckBake(model);
        r.True("bake made from the current shapes", c.status == WeaponBake::Fresh);
        if (c.status != WeaponBake::Fresh) {
            r.Summary((std::string("bake ") + WeaponBakes::StatusName(c.status) + ": run scripts\\bake-weapons.ps1").c_str());
            continue;
        }
        r.Max("pieces with no triangles", static_cast<float>(c.piecesMissing), 0.0f, "");
        r.Max("piece bounds off the recipe", c.boundsOff, 0.0015f, "m");
        r.Max("triangles facing in", c.flipped, 0.005f, "of triangles");
        char line[160];
        std::snprintf(line, sizeof(line), "%zu triangles, bounds within %.2f mm, %.2f%% facing in", c.triangles, c.boundsOff * 1000.0f, c.flipped * 100.0f);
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
            int cuts = 0;
            for (const WeaponShape& s : Weapons::Look(model).shapes) cuts += s.cut ? 1 : 0;
            std::printf("## %-15s hash %08x  %3zu shapes (%d cuts) -> %s\n", Weapons::Id(model), Weapons::RecipeHash(model), Weapons::Look(model).shapes.size(), cuts, path.string().c_str());
        }
        return 0;
    }
    if (what == "check") {
        int bad = 0;
        for (WeaponModel model : Weapons::All()) {
            const BakeCheck c = CheckBake(model);
            std::printf("## %-15s %-7s %7zu tris  pieces missing %d  bounds off %.2f mm  facing in %.2f%%  (%s)\n", Weapons::Id(model), WeaponBakes::StatusName(c.status), c.triangles, c.piecesMissing,
                        c.boundsOff * 1000.0f, c.flipped * 100.0f, WeaponBakes::Path(model).c_str());
            bad += c.status != WeaponBake::Fresh || c.piecesMissing > 0 || c.boundsOff > 0.0015f || c.flipped > 0.005f;
        }
        return bad > 0 ? 1 : 0;
    }
    std::puts("usage: loco_tests weapons recipe <dir> | weapons check");
    return 1;
}

std::vector<kit::Scenario> WeaponScenarios() {
    return {
        {"weapon_shoulder", WeaponShoulder},
        {"weapon_bakes", WeaponBakeCheck},
        {"weapon_reload", WeaponReload},
        {"weapon_menu", WeaponMenu},
    };
}
