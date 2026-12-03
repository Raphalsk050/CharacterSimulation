// Blend audit: every place where animations are mixed, measured.
//
//   blend_space_stand    the standing locomotion blend space on its own (no simulation): weights,
//   blend_space_crouch   cadence, how much a planted foot skates inside the mix, contacts,
//                        continuity along speed and around the directions
//   blend_layers         upper-body layers (weapon, aim, carry, reload, flinch) over the legs:
//                        layer weights move without steps and nothing leaks into the legs
//   blend_switches       lane changes (direction) and gear changes (speed) while moving: no pop
#include <cstdio>
#include <cstdlib>
#include "BlendAudit.h"
#include "TestKit.h"

using namespace kit;

namespace {

// Largest value seen and the query it was seen at.
struct Worst {
    float     value = -1e9f;
    glm::vec2 at{0.0f};
    void Take(float v, const glm::vec2& q) {
        if (v > value) {
            value = v;
            at    = q;
        }
    }
};

float WeightChange(const BlendRow& a, const BlendRow& b) {
    float sum = 0.0f;
    for (size_t i = 0; i < a.weights.size() && i < b.weights.size(); ++i) sum += std::abs(a.weights[i] - b.weights[i]);
    return sum;
}

void Check(Report& r, const char* key, const Worst& w, float limit, const char* unit) {
    char name[96];
    std::snprintf(name, sizeof(name), "%s (worst at %.2f, %.2f)", key, w.at.x, w.at.y);
    r.Max(name, w.value, limit, unit);
}

struct SpaceLimits {
    float lift     = 0.06f;  // m a planted ankle may rise
    float dirError = 52.0f;  // degrees the orientation warp has to cover
    bool  checkDir = true;
};

void SpaceChecks(Report& r, const BlendSpace2D& space, const Skeleton& sk, float topSpeed, const std::vector<float>& ringSpeeds, const SpaceLimits& lim) {
    // --- Along the forward speed axis --------------------------------------------------------
    Worst    sum, negative, slide, lift, ambiguous, spike, rateHigh, rateLow, step, dir, slideT, liftT, ambiguousT, spikeT;
    int      gearChanges = 0;
    BlendRow prev;
    bool     havePrev = false;
    auto take = [&](const BlendRow& row) {
        const glm::vec2 q     = row.query;
        float           speed = glm::length(q);
        sum.Take(std::abs(row.weightSum - 1.0f), q);
        negative.Take(-row.weightMin, q);
        if (row.stride <= 0.0f) return;
        // Two kinds of rows. Where one clip (all but) plays alone, or a gait fades into standing,
        // the strict limits hold: that is what is on screen for long. Half-way between a walk and
        // a jog there is no such thing as a gait (people change over within a step): those rows
        // are passed through in a fraction of a second and get limits of their own.
        const bool transit = row.topWeight < 0.9f && row.idleWeight < 0.05f;
        if (transit) {
            slideT.Take(row.slideP95 - (0.6f + 0.6f * speed), q);
            liftT.Take(row.plantedLift, q);
            ambiguousT.Take(row.ambiguous, q);
            spikeT.Take(row.wrapRatio, q);
            rateHigh.Take(row.rate, q);
            rateLow.Take(-row.rate, q);
            dir.Take(row.dirError, q);
            return;
        }
        slide.Take(row.slideP95 - (0.30f + 0.20f * speed), q);  // a clip alone skates a little at the edges of a stance
        lift.Take(row.plantedLift, q);
        // Below a shuffle the feet hand over from "stepping" to "standing" (see BlendSpace2D::Sample).
        if (speed >= 0.3f) ambiguous.Take(row.ambiguous, q);
        spike.Take(row.wrapRatio, q);
        rateHigh.Take(row.rate, q);
        rateLow.Take(-row.rate, q);
        dir.Take(row.dirError, q);
    };
    for (float v = 0.0f; v <= topSpeed + 1e-3f; v += 0.1f) {
        BlendRow row = AuditBlend(space, sk, glm::vec2(0.0f, v));
        take(row);
        if (havePrev) {
            float change = WeightChange(prev, row);
            if (prev.topWeight > 0.999f && row.topWeight > 0.999f && change > 1.5f) ++gearChanges;  // one clip replaced by another: a gear
            else step.Take(change, row.query);
        }
        prev     = row;
        havePrev = true;
    }
    // --- Around the directions ----------------------------------------------------------------
    int laneChanges = 0, rings = 0;
    for (float speed : ringSpeeds) {
        havePrev   = false;
        int  count = 0;
        bool whole = true;  // a whole clip plays all the way round (no idle mixed in)
        for (int d = 0; d <= 64; ++d) {
            float    a   = kTwoPi * static_cast<float>(d % 64) / 64.0f;
            BlendRow row = AuditBlend(space, sk, glm::vec2(std::sin(a), std::cos(a)) * speed);
            take(row);
            whole = whole && row.topWeight > 0.999f;
            if (havePrev && WeightChange(prev, row) > 1.5f) ++count;
            prev     = row;
            havePrev = true;
        }
        if (whole) {
            ++rings;
            laneChanges += count;
        }
    }
    Check(r, "weights sum off 1", sum, 1e-3f, "");
    Check(r, "negative weight", negative, 1e-5f, "");
    Check(r, "planted foot skates over allowance", slide, 0.0f, "m/s");
    Check(r, "planted ankle lifts", lift, lim.lift, "m");
    Check(r, "clips disagree on contact", ambiguous, 0.08f, "of cycle");
    Check(r, "pose spike in the cycle", spike, 4.5f, "x median");
    if (slideT.value > -1e8f) {
        Check(r, "between gaits: planted foot skates over allowance", slideT, 0.0f, "m/s");
        Check(r, "between gaits: planted ankle lifts", liftT, 0.15f, "m");
        Check(r, "between gaits: clips disagree on contact", ambiguousT, 0.30f, "of cycle");
        Check(r, "between gaits: pose spike in the cycle", spikeT, 7.0f, "x median");
    }
    Check(r, "playback rate high", rateHigh, 1.35f, "");
    r.Min("playback rate low", -rateLow.value, 0.75f, "");
    Check(r, "weights jump between 0.1 m/s steps", step, 0.5f, "");
    if (lim.checkDir) Check(r, "direction left to the warp", dir, lim.dirError, "deg");
    r.Max("gear changes along the forward axis", static_cast<float>(gearChanges), static_cast<float>(std::max(0, static_cast<int>(space.Samples().size()) - 2)), "");
    if (rings > 0) {
        r.Near("lane changes per turn", static_cast<float>(laneChanges) / static_cast<float>(rings), static_cast<float>(space.LaneCount() > 1 ? space.LaneCount() : 0), 0.01f);
    }
    char line[200];
    std::snprintf(line, sizeof(line), "slide+%.2f at %.1f  lift %.3f  ambig %.2f  rate %.2f..%.2f  warp %.0fdeg  lanes %d", slide.value, glm::length(slide.at), lift.value,
                  ambiguous.value, -rateLow.value, rateHigh.value, dir.value, space.LaneCount());
    r.Summary(line);
}

// The speeds the game holds for long: each must be one clip at close to its own speed.
void SteadyCheck(Report& r, const char* name, const BlendSpace2D& space, const Skeleton& sk, const glm::vec2& q) {
    BlendRow    row = AuditBlend(space, sk, q);
    std::string key = std::string(name) + ": one clip (" + row.mix + ")";
    r.Min(key.c_str(), row.topWeight, 0.9f, "");
    r.Near((std::string(name) + ": playback rate").c_str(), row.rate, 1.0f, 0.2f);
}

void SpaceStand(Simulation& sim, Report& r) {
    r.quiet                    = true;
    const Character&       p   = sim.Player();
    const CharacterTuning& t   = p.tuning;
    const BlendSpace2D&    space = p.StandSpace();
    r.prefix = "stand";
    SpaceChecks(r, space, p.Skel(), t.sprintSpeed, {0.4f, 0.8f, 1.2f, t.aimSpeed, 2.0f, t.aimJogSpeed}, {});
    r.prefix = "stand steady";
    SteadyCheck(r, "walk", space, p.Skel(), {0.0f, t.walkSpeed});
    SteadyCheck(r, "jog", space, p.Skel(), {0.0f, t.jogSpeed});
    SteadyCheck(r, "sprint", space, p.Skel(), {0.0f, t.sprintSpeed});
    const char* dirName[4] = {"forward", "left", "back", "right"};
    for (int d = 0; d < 4; ++d) {
        float     a = kTwoPi * static_cast<float>(d) / 4.0f;
        glm::vec2 dir(std::sin(a), std::cos(a));
        // Backwards the walk clip is slower than the others: it is the one place where the steady
        // aiming walk is a mix (of the two backward clips, which step alike).
        if (d != 2) SteadyCheck(r, (std::string("aim walk ") + dirName[d]).c_str(), space, p.Skel(), dir * t.aimSpeed);
        SteadyCheck(r, (std::string("aim jog ") + dirName[d]).c_str(), space, p.Skel(), dir * t.aimJogSpeed);
    }
    r.Summary("steady gaits checked: walk, jog, sprint, aim walk and aim jog in 4 directions");
}

void SpaceCrouch(Simulation& sim, Report& r) {
    r.quiet                  = true;
    const Character&    p    = sim.Player();
    const BlendSpace2D& space = p.CrouchSpace();
    r.prefix = "crouch";
    SpaceLimits lim;
    lim.lift     = 0.16f;  // the sneak rolls over the ball of the foot: the ankle rises while the toes hold
    lim.checkDir = false;  // one forward clip: sideways and backwards are the warp's and the reversed cycle's job
    SpaceChecks(r, space, p.Skel(), p.tuning.crouchSpeed, {}, lim);
    r.prefix = "crouch steady";
    SteadyCheck(r, "crouch walk", space, p.Skel(), {0.0f, p.tuning.crouchSpeed});
    r.Summary("steady crouch walk checked");
}

// ---------------------------------------------------------------------------------------------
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

struct Kit {
    const char* name;
    int         weapon;  // 0 none, 1 pistol, 2 rifle
    bool        can, crate;
};

bool Equip(Simulation& sim, const Kit& k) {
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Run(sim, 0.3f, nullptr);
    Character& p = sim.Player();
    if (k.can) Give(sim, PropLibrary::Can());
    if (k.weapon) Give(sim, k.weapon == 1 ? PropLibrary::Pistol() : PropLibrary::Rifle());
    if (k.crate) Give(sim, PropLibrary::Crate(), 0.19f, 0.7f);
    Run(sim, 0.4f, nullptr);
    if (k.weapon && p.Equipped() == WeaponKind::None) return false;
    if (k.can && p.ItemInHand(kLeft) < 0) return false;
    if (k.crate && p.TwoHandItem() < 0) return false;
    return true;
}

// Layer weights and what they do to the legs, through a script that turns every layer on and off
// while the legs go through idle, jog, strafe and crouch.
void Layers(Simulation& sim, Report& r) {
    r.quiet = true;
    const Kit kits[] = {{"unarmed", 0, false, false}, {"pistol", 1, false, false}, {"rifle", 2, false, false},
                        {"pistol+can", 1, true, false}, {"rifle+can", 2, true, false}, {"crate", 0, false, true}};
    for (const Kit& k : kits) {
        r.prefix = k.name;
        if (!Equip(sim, k)) {
            r.True("loadout set up", false);
            continue;
        }
        Character& p = sim.Player();
        float      last[4] = {p.Debug().weaponAlpha, p.Debug().aimAlpha, p.Debug().carryAlpha, p.Debug().crouchAlpha};
        float      stepMax[4] = {0, 0, 0, 0}, low = 1.0f, high = 0.0f, leak = 0.0f;
        float      seen[4] = {0, 0, 0, 0};
        Recorder   rec;
        Run(sim, 11.0f, [&](float t) {
            PlayerControls c;
            if (t >= 1.0f && t < 2.5f) c.move = {0.0f, 1.0f};                     // jog
            if (t >= 2.5f && t < 4.0f) c.move = {-1.0f, 0.0f}, c.aim = true;      // strafe, aiming
            if (t >= 4.0f && t < 5.0f) c.aim = true, c.fire = std::fmod(t, 0.3f) < 0.1f;
            if (t >= 5.0f && t < 6.2f) c.move = {0.0f, -1.0f}, c.aim = true, c.crouch = true;
            if (t >= 6.2f && t < 7.2f) c.move = {0.0f, 1.0f}, c.walk = true;
            if (t >= 7.2f && t < 7.2f + kDt * 1.5f) c.reload = true;
            if (t >= 7.2f && t < 8.4f) c.move = {0.0f, 1.0f};
            if (t >= 8.4f && t < 8.4f + kDt * 1.5f) c.equip = 0;                  // holster while jogging
            if (t >= 8.4f && t < 9.6f) c.move = {0.0f, 1.0f};
            if (t >= 9.6f && t < 9.6f + kDt * 1.5f) c.equip = k.weapon;           // and draw again, standing
            return c;
        }, &rec, [&](float) {
            const auto& d      = p.Debug();
            const float now[4] = {d.weaponAlpha, d.aimAlpha, d.carryAlpha, d.crouchAlpha};
            for (int i = 0; i < 4; ++i) {
                stepMax[i] = std::max(stepMax[i], std::abs(now[i] - last[i]));
                seen[i]    = std::max(seen[i], now[i]);
                low        = std::min(low, now[i]);
                high       = std::max(high, now[i]);
                last[i]    = now[i];
            }
            leak = std::max(leak, p.Metrics().upperLeak);
        });
        r.Max("weapon layer weight step per tick", stepMax[0], 0.14f, "");
        r.Max("aim weight step per tick", stepMax[1], 0.14f, "");
        r.Max("carry weight step per tick", stepMax[2], 0.14f, "");
        r.Max("crouch weight step per tick", stepMax[3], 0.14f, "");
        r.Min("layer weight lowest", low, 0.0f, "");
        r.Max("layer weight highest", high, 1.0f, "");
        r.Max("upper-body layers move a leg bone", leak, 0.5f, "deg");
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        r.Max("pose accel max", rec.poseAccel.Max(), 6000.0f, "rad/s2");
        r.True("no NaN", rec.nanFrames == 0);
        // The script must really have exercised the layers it claims to.
        if (k.weapon) r.Min("weapon layer was fully on", seen[0], 0.99f, "");
        if (k.weapon) r.Min("aim was fully on", seen[1], 0.99f, "");
        if (k.crate) r.Min("carry layer was fully on", seen[2], 0.99f, "");
        if (!k.crate) r.Min("crouch was fully on", seen[3], 0.99f, "");
        if (k.weapon) r.Max("weapon grip to palm max", rec.gripError.Max(), 0.02f, "m");
        char line[160];
        std::snprintf(line, sizeof(line), "steps w %.3f a %.3f c %.3f k %.3f  leak %.2fdeg  accel99 %4.0f max %4.0f", stepMax[0], stepMax[1], stepMax[2], stepMax[3], leak,
                      rec.poseAccel.Pct(0.99f), rec.poseAccel.Max());
        r.Summary(line);
    }
}

// ---------------------------------------------------------------------------------------------
// Aiming and walking in a slow full circle: the legs go through every lane; then sideways
// with the stick pushed more and less: the side lane changes gear. Each change must be clean.
void Switches(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Case {
        const char* name;
        bool        fast, crouch;
        int         weapon;
    };
    const Case cases[] = {{"pistol aim walk, full circle", false, false, 1}, {"pistol aim jog, full circle", true, false, 1}, {"rifle aim jog, full circle", true, false, 2},
                          {"pistol crouch aim, full circle", false, true, 1}};
    for (const Case& cs : cases) {
        r.prefix = cs.name;
        if (!Equip(sim, {"", cs.weapon, false, false})) {
            r.True("loadout set up", false);
            continue;
        }
        Character& p = sim.Player();
        Run(sim, 1.0f, [&](float) {
            PlayerControls c;
            c.aim    = true;
            c.crouch = cs.crouch;
            c.move   = {0.0f, 1.0f};
            c.sprint = cs.fast;
            return c;
        });
        const float turn  = 8.0f;  // seconds per revolution
        int         before = p.Debug().switches;
        float       warp   = 0.0f;
        Recorder    rec;
        Run(sim, turn, [&](float t) {
            float          a = kTwoPi * t / turn;
            PlayerControls c;
            c.aim    = true;
            c.crouch = cs.crouch;
            c.sprint = cs.fast;
            c.move   = {std::sin(a), std::cos(a)};
            return c;
        }, &rec, [&](float) { warp = std::max(warp, std::abs(p.Debug().warpDeg)); });
        int   switches = p.Debug().switches - before;
        float target   = cs.crouch ? (cs.fast ? p.tuning.crouchRunSpeed : p.tuning.crouchSpeed) : cs.fast ? p.tuning.aimJogSpeed : p.tuning.aimSpeed;
        // Standing: one change per lane in a turn (four, or eight with the diagonal clips). Crouched
        // there is one clip, which runs backwards for the rear half: two changes.
        const float lanes = static_cast<float>(p.StandSpace().LaneCount());
        r.Near("clip switches in the turn", static_cast<float>(switches), cs.crouch ? 2.0f : lanes, cs.crouch ? 0.01f : 1.01f);
        r.Max("orientation warp max", warp, 66.0f, "deg");
        r.Near("speed held (mean)", rec.speed.Mean(), target, std::max(0.12f, target * 0.08f), "m/s");
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
        r.Max("pose accel max", rec.poseAccel.Max(), 6000.0f, "rad/s2");
        r.Max("foot slide p95", rec.slide.Pct(0.95f), 0.4f, "m/s");
        r.Max("aim error p95", rec.aimError.Pct(0.95f), 3.0f, "deg");
        r.Min("foot penetration min", rec.penetration.Min(), -0.06f, "m");
        r.True("no NaN", rec.nanFrames == 0);
        char line[160];
        std::snprintf(line, sizeof(line), "switches %d  warp %.0fdeg  v %.2f/%.2f  accel99 %4.0f max %4.0f  slide95 %.2f  aim95 %.1f", switches, warp, rec.speed.Mean(), target,
                      rec.poseAccel.Pct(0.99f), rec.poseAccel.Max(), rec.slide.Pct(0.95f), rec.aimError.Pct(0.95f));
        r.Summary(line);
    }

    r.prefix = "pistol aim, sideways, stick in and out";
    if (!Equip(sim, {"", 1, false, false})) {
        r.True("loadout set up", false);
        return;
    }
    Character& p      = sim.Player();
    int        before = p.Debug().switches;
    Recorder   rec;
    Run(sim, 6.0f, [&](float t) {
        PlayerControls c;
        c.aim    = true;
        c.sprint = true;
        float m  = 0.55f + 0.45f * (0.5f - 0.5f * std::cos(kTwoPi * t / 6.0f));  // 0.55 -> 1 -> 0.55 of the aim jog speed
        c.move   = {-m, 0.0f};
        return c;
    }, &rec);
    int switches = p.Debug().switches - before;
    // Whether the side lane mixes its walk and run or changes gear between them depends on the
    // clips (BlendSpace2D::Analyze decides). Either way: at most one change up, one down and the
    // lane change at the start, and none of them may show.
    r.Max("clip switches (no flicker)", static_cast<float>(switches), 3.0f, "");
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
    r.Max("pose accel max", rec.poseAccel.Max(), 6000.0f, "rad/s2");
    r.Max("foot slide p95", rec.slide.Pct(0.95f), 0.4f, "m/s");
    r.Max("aim error p95", rec.aimError.Pct(0.95f), 3.0f, "deg");
    char line[160];
    std::snprintf(line, sizeof(line), "switches %d  accel99 %4.0f max %4.0f  slide95 %.2f  aim95 %.1f", switches, rec.poseAccel.Pct(0.99f), rec.poseAccel.Max(), rec.slide.Pct(0.95f),
                  rec.aimError.Pct(0.95f));
    r.Summary(line);
}

// ---------------------------------------------------------------------------------------------
// Every clip that comes from another rig, against the source pose evaluated on the source rig:
// the conversion must not change where a limb points, how a hand or a foot is turned, how far
// apart the hands are, or how the trunk is held.
void ConversionAudit(Simulation& sim, Report& r) {
    r.quiet = true;
    int   converted = 0;
    float worstLimb = 0.0f, worstHand = 0.0f, worstGap = 0.0f, worstTorso = 0.0f;
    for (const auto& slot : sim.Anims().Slots()) {
        if (!slot.clip || !slot.report.converted) continue;
        ++converted;
        const auto& a = slot.report;
        r.prefix      = slot.name;
        r.Max("limb direction error", a.limbDirError, 1.0f, "deg");
        r.Max("hand orientation error", a.handTwistError, 10.0f, "deg");  // what is left is the two rigs' own hand shapes
        r.Max("foot orientation error", a.footTwistError, 3.0f, "deg");
        // Hands and feet are only put where the source has them for clips that ask for it
        // ("convert": "position"); for the others the difference is reported, not judged.
        if (slot.settings.positionSpace) {
            r.Max("hands apart: off the source", a.handGapError, 0.01f, "m");
            r.Max("hips above the ground: off the source", a.hipHeightError, 0.01f, "m");
        }
        r.Max("trunk posture: off the source", a.torsoDirError, 16.0f, "deg");
        if (std::getenv("LOCO_CONVERT_TRACE")) {
            std::printf("## trunk %-22s hips-chest %5.1f..%5.1f  chest-head %5.1f..%5.1f deg%c", slot.name.c_str(), a.torsoLow[0], a.torsoLow[1], a.torsoHigh[0], a.torsoHigh[1], 10);
        }
        // Neither doubled nor collapsed (units, scale): standing height, more or less, where the clip
        // has the body on its feet. That is its first frame, or, for one that begins lying on the
        // ground (getting up), its last.
        const float standing = std::abs(a.hipHeightRatio - 0.75f) <= std::abs(a.hipHeightRatioEnd - 0.75f) ? a.hipHeightRatio : a.hipHeightRatioEnd;
        r.Near("hips height at the first frame or the last / standing", standing, 0.75f, 0.45f);
        worstLimb  = std::max(worstLimb, a.limbDirError);
        worstHand  = std::max(worstHand, a.handTwistError);
        worstGap   = std::max(worstGap, a.handGapError);
        worstTorso = std::max(worstTorso, a.torsoDirError);
    }
    r.prefix = "converted clips";
    r.Min("clips audited", static_cast<float>(converted), 1.0f, "");
    char line[200];
    std::snprintf(line, sizeof(line), "%d clips  worst: limb %.1f deg  hand %.1f deg  hands apart %.1f cm  trunk %.1f deg", converted, worstLimb, worstHand, worstGap * 100.0f, worstTorso);
    r.Summary(line);
}

}  // namespace

std::vector<kit::Scenario> BlendScenarios() {
    return {
        {"conversion_audit", ConversionAudit},
        {"blend_space_stand", SpaceStand},
        {"blend_space_crouch", SpaceCrouch},
        {"blend_layers", Layers},
        {"blend_switches", Switches},
    };
}
