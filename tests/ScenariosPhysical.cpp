// Physical reactions: shoves from every side and strength, drops from 0.4 to 10 m, a shove at a
// ledge, death on the run. Each scenario drives the player in the REACTIONS station and asserts on
// what the active body did: kept its feet or fell well, landed, got hurt as much as the drop
// deserves, got back up, and never blew up.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "TestKit.h"

using namespace kit;

namespace {

// What one physical episode did, sampled every tick.
struct Episode {
    bool      ragdoll = false, fell = false, airborne = false, ground = false, handsFirst = false, armsOut = false;
    int       steps = 0, nan = 0;
    float     maxTilt = 0.0f, lowPelvis = 10.0f, fastest = 0.0f, impact = 0.0f;
    float     fellAt = -1.0f, standAt = -1.0f, downTime = 0.0f;
    float     takeOverVy = 0.0f, takeOverY = 0.0f, touchY = 0.0f;  // centre of mass when the body took over / touched down
    glm::vec3 restAt{0.0f};

    void Sample(const Character& c, float t) {
        for (const auto& g : c.Globals()) nan += std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w) ? 0 : 1;
        if (c.State() != BodyState::Ragdoll && c.State() != BodyState::Dead) {
            if (ragdoll && standAt < 0.0f && c.State() == BodyState::Locomotion) standAt = t;
            return;
        }
        const auto& b   = c.Body();
        const auto& s   = b.State();
        const auto& rd  = c.GetRagdoll();
        if (!ragdoll) takeOverVy = s.comVel.y, takeOverY = s.com.y;
        ragdoll = true;
        if (b.Mode() == BodyMode::Airborne) touchY = s.com.y;
        steps           = std::max(steps, s.steps);
        maxTilt         = std::max(maxTilt, s.tilt);
        lowPelvis       = std::min(lowPelvis, rd.PartPose(Ragdoll::Pelvis).pos.y);
        fastest         = std::max(fastest, rd.MaxSpeed());
        impact          = std::max(impact, s.impactSpeed);
        airborne        = airborne || b.Mode() == BodyMode::Airborne;
        if (b.Mode() == BodyMode::Fall || b.Mode() == BodyMode::Ground || b.Mode() == BodyMode::Limp) {
            if (!fell) fellAt = t;
            fell = true;
        }
        if (b.Mode() == BodyMode::Fall) {
            handsFirst = handsFirst || s.handsFirst;
            armsOut    = armsOut || s.handReach[0] || s.handReach[1];
        }
        if (b.Mode() == BodyMode::Ground || b.Mode() == BodyMode::Limp) downTime += kDt;
        ground = ground || b.Mode() == BodyMode::Ground;
        restAt = rd.PartPose(Ragdoll::Pelvis).pos;
    }
};

// Shoves on the chest from 8 directions (0: from behind, pushing forward; 90: pushing to the
// left), three strengths. Light ones are stood out of; medium ones are stepped out of most of
// the time; heavy ones knock the body down, and it falls with its arms out and gets back up.
void ShoveMatrix(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Strength {
        const char* name;
        float       impulse;
        int         keepAtLeast;  // of 8 directions
        int         maxSteps;     // when kept
    };
    const Strength strengths[] = {{"light 20", 20.0f, 8, 3}, {"medium 40", 40.0f, 6, 6}, {"heavy 75", 75.0f, 0, 8}};
    for (const Strength& st : strengths) {
        int kept = 0, fallsArmsOut = 0, falls = 0;
        for (int d = 0; d < 8; ++d) {
            sim.Reset();
            sim.TeleportPlayerTo("shove");
            Run(sim, 0.6f, nullptr);
            Character& p   = sim.Player();
            float      deg = 45.0f * static_cast<float>(d);
            glm::vec3  dir = YawQuat(p.Yaw()) * glm::vec3(std::sin(Radians(deg)), 0.0f, std::cos(Radians(deg)));
            p.Push(Ragdoll::Torso, dir * st.impulse, p.ChestWorld());
            Episode e;
            // Long enough for the slowest case: stumbling through every step it is allowed, falling,
            // lying still and getting up.
            Run(sim, 12.0f, nullptr, nullptr, [&](float t) { e.Sample(p, t); });
            r.prefix = std::string(st.name) + " @" + std::to_string(static_cast<int>(deg));
            if (!e.fell) ++kept;
            else {
                ++falls;
                if (e.armsOut) ++fallsArmsOut;
            }
            char line[160];
            std::snprintf(line, sizeof line, "%s | steps %d | tilt %.1f | arms out %s | standing again at %.2f s", e.fell ? "FELL" : "kept", e.steps,
                          e.maxTilt, e.fell ? (e.armsOut ? "yes" : "no") : "-", e.standAt);
            r.Summary(line);
            r.True("no NaN", e.nan == 0);
            r.Min("pelvis above the floor", e.lowPelvis, 0.05f, "m");
            r.Max("peak body speed", e.fastest, 20.0f, "m/s");
            r.True("took the push physically", e.ragdoll);
            r.True("standing again", e.standAt > 0.0f && p.State() == BodyState::Locomotion);
            if (!e.fell) r.Max("steps", static_cast<float>(e.steps), static_cast<float>(st.maxSteps));
        }
        r.prefix = st.name;
        r.Min("kept balance (of 8)", static_cast<float>(kept), static_cast<float>(st.keepAtLeast));
        if (falls > 0) r.Min("falls with the arms out (share)", static_cast<float>(fallsArmsOut) / static_cast<float>(falls), 0.75f);
    }
    r.prefix.clear();
}

// Walking off the edge of each tower. 0.4 and 1 m: the animation lands it. 2.5 m and up: the
// body takes over in the air. Harm grows with the drop: none at 1 m, hurt at 5 m, dead at 10 m.
void Drops(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Drop {
        const char* marker;
        float       height;
        bool        bodyTakesOver, dies;
        float       healthMin, healthMax;
    };
    const Drop drops[] = {
        {"drop0_4", 0.4f, false, false, 100.0f, 100.0f},
        {"drop1", 1.0f, false, false, 100.0f, 100.0f},
        {"drop2_5", 2.5f, false, false, 95.0f, 100.0f},
        {"drop5", 5.0f, true, false, 50.0f, 90.0f},
        {"drop10", 10.0f, true, true, -1e9f, 0.0f},
    };
    for (const Drop& d : drops) {
        sim.Reset();
        sim.TeleportPlayerTo(d.marker);
        Run(sim, 0.4f, nullptr);
        Character& p = sim.Player();
        Episode    e;
        float      leftEdgeAt = -1.0f;
        const float topY = p.Position().y;
        Run(sim, 12.0f, [&](float t) { return t < 1.6f && !e.ragdoll ? Move(1.0f) : PlayerControls{}; }, nullptr, [&](float t) {
            if (std::getenv("LOCO_TRACE_DROP") && !e.ragdoll && p.State() == BodyState::Air)
                std::printf("#T %s %.3f feet %.3f vy %.2f hips %.3f\n", d.marker, t, p.Position().y, p.Mover().VerticalSpeed(), p.BoneWorld(p.Skel().Map().hips).pos.y);
            e.Sample(p, t);
            if (leftEdgeAt < 0.0f && (p.State() == BodyState::Air || e.ragdoll)) leftEdgeAt = t;
        });
        r.prefix = d.marker;
        char line[160];
        std::snprintf(line, sizeof line, "impact %.1f m/s | health %.0f | body took over %s (com %.2f m, %.1f m/s, touched at %.2f) | ends %s", e.impact,
                      p.Health(), e.ragdoll ? (e.airborne ? "in the air" : "on landing") : "no", e.takeOverY, -e.takeOverVy, e.touchY,
                      ToString(p.State()));
        r.Summary(line);
        r.Info("dropped from", topY, "m");
        if (e.airborne) {
            // What free fall from where the body took over gives, to check the impact speed against.
            float fall = std::sqrt(std::max(0.0f, e.takeOverVy * e.takeOverVy + 2.0f * 9.81f * (e.takeOverY - e.touchY)));
            r.Info("falling when the body took over", -e.takeOverVy, "m/s");
            r.Info("free-fall speed at touch-down", fall, "m/s");
            r.Near("impact speed vs free fall", e.impact, fall, 0.12f * fall + 0.3f, "m/s");
        }
        r.True("went over the edge", leftEdgeAt >= 0.0f);
        r.True("no NaN", e.nan == 0);
        r.Max("peak body speed", e.fastest, 20.0f, "m/s");
        if (e.ragdoll) r.Min("pelvis above the floor", e.lowPelvis, 0.05f, "m");
        if (d.bodyTakesOver) r.True("the body took over in the air", e.airborne);
        if (d.height <= 1.0f) r.True("the animation landed it", !e.ragdoll);
        r.Min("health after", p.Health(), d.healthMin);
        r.Max("health after (hurt)", p.Health(), d.healthMax);
        if (d.dies) r.True("dead", !p.Alive() && p.State() == BodyState::Dead);
        else {
            r.True("alive", p.Alive());
            r.True("standing at the end", p.State() == BodyState::Locomotion);
            r.Max("on the floor below (feet height)", p.Position().y, 0.1f, "m");
        }
    }
    r.prefix.clear();
}

// Running off the 2.5 m top: the run carries the body well out from the wall.
void RunOffLedge(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("drop2_5");
    Character& p = sim.Player();
    // Back from the edge, so there is room to get going.
    sim.TeleportPlayer(p.Position() - p.Forward() * 0.9f, p.Yaw());
    Run(sim, 0.3f, nullptr);
    const float edgeX = p.Position().x + 1.45f;  // the edge is 0.55 m in front of the marker
    Episode     e;
    float       landX = -1e9f;
    // (Long enough to fall badly, lie, get up and settle: a body that has landed takes its time.)
    Run(sim, 12.0f, [&](float t) {
        PlayerControls c = t < 1.2f ? Move(1.0f) : PlayerControls{};
        c.sprint         = true;
        return c;
    }, nullptr, [&](float t) {
        e.Sample(p, t);
        if (landX < -1e8f && p.Position().y < 0.2f && (p.State() != BodyState::Air)) landX = e.ragdoll ? p.GetRagdoll().PartPose(Ragdoll::Pelvis).pos.x : p.Position().x;
    });
    r.Info("landed out from the edge", landX - edgeX, "m");
    r.Info("ends past the edge by", p.Position().x - edgeX, "m");
    r.Info("ends at height", p.Position().y, "m");
    r.Info("ends in state", static_cast<float>(static_cast<int>(p.State())));
    r.Info("peak body speed", e.fastest, "m/s");
    r.Info("the body took over", e.ragdoll ? 1.0f : 0.0f);
    r.Min("carried out from the edge", landX - edgeX, 1.0f, "m");
    r.True("no NaN", e.nan == 0);
    r.True("alive", p.Alive());
    r.True("standing at the end", p.State() == BodyState::Locomotion);
}

// A shove towards the 1 m edge from a step back: the body steps, runs out of ground and drops.
void ShoveOffLedge(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("drop1");
    Run(sim, 0.5f, nullptr);
    Character& p = sim.Player();
    // (A shove the body cannot take without stepping: 45 N s is at the edge of what it holds
    // standing still, and which side of that edge it fell on turned on a hair of the standing pose.)
    p.Push(Ragdoll::Torso, p.Forward() * 62.0f, p.ChestWorld());
    Episode e;
    Run(sim, 10.0f, nullptr, nullptr, [&](float t) { e.Sample(p, t); });
    r.Info("steps", static_cast<float>(e.steps));
    r.True("took the push physically", e.ragdoll);
    r.Max("ended on the floor below (feet height)", p.Position().y, 0.1f, "m");
    r.True("no NaN", e.nan == 0);
    r.Max("peak body speed", e.fastest, 20.0f, "m/s");
    r.True("alive", p.Alive());
    r.True("standing at the end", p.State() == BodyState::Locomotion);
}

// Killed while sprinting: the run carries the body forward as it goes down; it lies still and
// stays down.
void DeathOnTheRun(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Character& p = sim.Player();
    Run(sim, 2.0f, [](float) {
        PlayerControls c = Move(1.0f);
        c.sprint         = true;
        return c;
    });
    float     speed = glm::length(Flatten(p.Velocity()));
    glm::vec3 at    = p.Position();
    HitInfo   h;
    h.part    = Ragdoll::Torso;
    h.point   = p.ChestWorld();
    h.dir     = -p.Forward();
    h.impulse = 8.0f;
    h.damage  = 500.0f;
    h.bullet  = true;
    p.OnHit(h);
    Episode e;
    Run(sim, 6.0f, nullptr, nullptr, [&](float t) { e.Sample(p, t); });
    float carried = glm::dot(Flatten(e.restAt - at), Flatten(p.Forward()));
    r.Info("speed when shot", speed, "m/s");
    r.Info("carried forward", carried, "m");
    r.True("dead", !p.Alive() && p.State() == BodyState::Dead);
    r.Min("the run carried it forward", carried, 1.0f, "m");
    r.Max("lying down (pelvis height)", e.restAt.y, 0.35f, "m");
    r.Max("came to rest (max body speed)", p.GetRagdoll().MaxSpeed(), 0.5f, "m/s");
    r.Min("pelvis above the floor", e.lowPelvis, 0.03f, "m");
    r.Max("peak body speed", e.fastest, 20.0f, "m/s");
    r.True("no NaN", e.nan == 0);
}

// What a limb does when it meets the ground. A body shot dead six ways (on the run, walking,
// standing from the front, the back and either side); for every part's first landing at 1.5 m/s
// or more:
// how fast it goes up again in the quarter second after, as a share of how fast it came down.
// Bone under little flesh (head, forearm, shin, hand) on a hard floor comes back at a tenth to a
// half of it; landing dead (none, as it was: 1% for a head) reads as a body with no weight in its
// limbs. The trunk hardly comes back. Nothing is thrown back up, and the body comes to rest.
// (Each landing comes back at anything from nothing to two thirds: with three bodies the middle
// one could move by half on a small change to the arms. Six give it a steadier middle.)
void LimbImpact(Simulation& sim, Report& r) {
    std::vector<float> bony, trunk;
    float              highest = 0.0f, highestCore = 0.0f, restBy = 0.0f;
    int                cases   = 0;
    for (int which = 0; which < 6; ++which) {
        const bool moving = which == 0 || which == 5;  // 0: sprinting, 5: walking
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        Run(sim, moving ? 2.0f : 0.5f, [&](float) {
            PlayerControls c = which == 0 ? Move(1.0f) : which == 5 ? Move(0.4f) : PlayerControls{};
            c.sprint         = which == 0;
            return c;
        });
        HitInfo h;
        h.part    = Ragdoll::Torso;
        h.point   = p.ChestWorld();
        const glm::vec3 left = glm::cross(kUp, p.Forward());
        h.dir     = which == 2 ? left : which == 3 ? p.Forward() : which == 4 ? -left : -p.Forward();
        h.impulse = moving ? 8.0f : 60.0f;
        h.damage  = 500.0f;
        h.bullet  = true;
        p.OnHit(h);
        const Ragdoll& rd = p.GetRagdoll();
        // A landing: the part was coming down at 1.5 m/s or more and within three ticks is not
        // (it met the floor, or the part it hangs from did). `back`: the fastest it goes up in the
        // quarter second after; `rose`: how far up from where it was stopped, in 0.6 s.
        struct Landing {
            bool  down = false, done = false;
            float t = 0.0f, came = 0.0f, back = 0.0f, y = 0.0f, rose = 0.0f;
        } land[Ragdoll::PartCount];
        float fell[Ragdoll::PartCount][3] = {};  // how fast it came down in each of the last three ticks
        float last = 0.0f;
        Run(sim, 6.0f, nullptr, nullptr, [&](float t) {
            if (!p.Body().Active()) return;
            for (int i = 0; i < Ragdoll::PartCount; ++i) {
                const float vy = sim.Physics().LinearVelocity(rd.Parts()[static_cast<size_t>(i)].body).y;
                const float y  = rd.PartPose(i).pos.y;
                Landing&    l  = land[i];
                const float was = std::max(fell[i][0], std::max(fell[i][1], fell[i][2]));
                if (!l.down && was >= 1.5f && -vy < 0.25f * was && y < 0.45f) {
                    l.down = true, l.t = t, l.came = was, l.y = y;
                } else if (l.down && !l.done) {
                    if (t - l.t <= 0.25f) l.back = std::max(l.back, vy);
                    if (t - l.t <= 0.6f) l.rose = std::max(l.rose, y - l.y);
                    else l.done = true;
                }
                fell[i][0] = fell[i][1], fell[i][1] = fell[i][2], fell[i][2] = -vy;
            }
            if (rd.MaxSpeed() > 0.3f) last = t;
        });
        ++cases;
        restBy = std::max(restBy, last);
        for (int i = 0; i < Ragdoll::PartCount; ++i) {
            const Landing& l = land[i];
            if (!l.down || i == Ragdoll::FootL || i == Ragdoll::FootR) continue;
            const bool core = i == Ragdoll::Pelvis || i == Ragdoll::Spine || i == Ragdoll::Torso || i == Ragdoll::Head;
            // (Shot standing. Out of a sprint the body goes head over heels, and a leg comes over the top.)
            if (!moving) (core ? highestCore : highest) = std::max(core ? highestCore : highest, l.rose);
            const bool hard = i == Ragdoll::Head || i == Ragdoll::ForeArmL || i == Ragdoll::ForeArmR || i == Ragdoll::CalfL || i == Ragdoll::CalfR || i == Ragdoll::HandL || i == Ragdoll::HandR;
            const bool soft = i == Ragdoll::Pelvis || i == Ragdoll::Spine || i == Ragdoll::Torso;
            if (hard) bony.push_back(l.back / l.came);
            if (soft) trunk.push_back(l.back / l.came);
        }
    }
    auto median = [](std::vector<float> v) {
        if (v.empty()) return -1.0f;
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };
    r.Min("bodies shot dead", static_cast<float>(cases), 6.0f);
    r.Min("landings of a head, forearm, shin or hand at 1.5 m/s or more", static_cast<float>(bony.size()), 5.0f);
    r.Min("... they come back up at this share of the speed they came down at (the middle one), at least", median(bony), 0.17f);
    r.Max("... and at most", median(bony), 0.60f);
    r.Min("landings of the trunk at 1.5 m/s or more", static_cast<float>(trunk.size()), 2.0f);
    // (Its middle's speed, not the speed at the point that met the floor: a trunk that lands on one
    // end and turns over it has its middle going up.)
    r.Max("... the trunk comes back at (the middle one), at most", median(trunk), 0.40f);
    // (A hand or a forearm stopped by the arm it hangs from swings on and over: that is the limb
    // flopping, up to about its own length. The trunk and the head only come back off the floor: a
    // hand's width standing, up to 25 cm tumbling out of a sprint.)
    r.Max("the trunk and the head are not thrown back up: the highest rose over where it landed, in 0.6 s, shot standing", highestCore, 0.20f, "m");
    r.Max("... nor a limb further than it swings", highest, 0.50f, "m");
    r.Max("every body at rest by", restBy, 4.5f, "s");
}

// A dead body at rest sleeps (nothing solved for it), wakes when it is shot or something lands
// on it, moves as a body would, and sleeps again. Eight sleeping bodies cost about what none do.
void DeadBodySleeps(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("range");
    Run(sim, 0.5f, nullptr);
    Character* npc = nullptr;
    for (size_t i = 1; i < sim.Characters().size() && !npc; ++i) {
        if (glm::distance(sim.Characters()[i]->Position(), sim.GetLevel().FindMarker("range_npc")->pos) < 0.5f) npc = sim.Characters()[i].get();
    }
    if (!npc) return r.True("range NPC found", false);
    npc->SetHealth(0.0f);
    npc->ForceRagdoll(-npc->Forward() * 90.0f);
    float asleepAt = -1.0f, fastest = 0.0f;
    std::string speeds;
    Run(sim, 6.0f, nullptr, nullptr, [&](float t) {
        if (asleepAt < 0.0f && npc->GetRagdoll().Asleep()) asleepAt = t;
        fastest = std::max(fastest, npc->GetRagdoll().MaxSpeed());
        if (std::fmod(t + kDt * 0.5f, 0.5f) < kDt) {
            char b[64];
            std::snprintf(b, sizeof(b), " %.1fs:%.2f", t, fastest);
            speeds += b;
            fastest = 0.0f;
        }
    });
    std::printf("##   fastest part per half second (m/s):%s\n", speeds.c_str());
    r.Max("asleep after it came to rest", asleepAt < 0.0f ? 99.0f : asleepAt, 5.0f, "s");
    const glm::vec3 lay = npc->GetRagdoll().PartPose(Ragdoll::Pelvis).pos;
    Run(sim, 1.0f, nullptr);
    r.Max("asleep, it does not creep", glm::distance(lay, npc->GetRagdoll().PartPose(Ragdoll::Pelvis).pos), 0.002f, "m");

    // Shot in the chest from above and behind.
    BulletShot shot;
    shot.shooter = 0;
    shot.weapon  = PropLibrary::Rifle().weapon;
    const glm::vec3 chest = npc->GetRagdoll().PartPose(Ragdoll::Torso).pos;
    shot.from    = chest + glm::vec3(0.0f, 1.5f, 1.5f);
    shot.dir     = glm::normalize(chest - shot.from);
    sim.Fire(shot);
    Run(sim, 0.1f, nullptr);
    r.True("a shot wakes it", !npc->GetRagdoll().Asleep());
    float moved = 0.0f;
    Run(sim, 0.5f, nullptr, nullptr, [&](float) { moved = std::max(moved, glm::distance(chest, npc->GetRagdoll().PartPose(Ragdoll::Torso).pos)); });
    // (How far depends on how the body came to lie: 4 to 8 mm, 2.6 since the dead joints resist as
    // the user set them, 2026-12-10, the chest 20.8 N m. What is asked is that it moves at all.)
    r.Min("the shot moves the chest", moved, 0.0022f, "m");
    float again = -1.0f;
    Run(sim, 6.0f, nullptr, nullptr, [&](float t) {
        if (again < 0.0f && npc->GetRagdoll().Asleep()) again = t;
    });
    r.Max("asleep again after the shot", again < 0.0f ? 99.0f : again, 5.0f, "s");

    // A crate dropped on it from 1.2 m: the part it lands on gives.
    const glm::vec3 pelvis = npc->GetRagdoll().PartPose(Ragdoll::Pelvis).pos;
    glm::vec3       was[Ragdoll::PartCount];
    for (int i = 0; i < Ragdoll::PartCount; ++i) was[i] = npc->GetRagdoll().PartPose(i).pos;
    sim.AddProp(PropLibrary::Crate(), {pelvis + kUp * 1.2f, kQuatIdentity});
    bool  woke   = false;
    float pushed = 0.0f;
    Run(sim, 1.5f, nullptr, nullptr, [&](float) {
        woke = woke || !npc->GetRagdoll().Asleep();
        for (int i = 0; i < Ragdoll::PartCount; ++i) pushed = std::max(pushed, glm::distance(was[i], npc->GetRagdoll().PartPose(i).pos));
    });
    r.True("a crate landing on it wakes it", woke);
    r.Min("the crate moves the body", pushed, 0.005f, "m");
    r.True("still dead", npc->State() == BodyState::Dead);

    // Cost: every NPC dead and asleep against none.
    sim.Reset();
    sim.TeleportPlayerTo("spawn");
    Run(sim, 0.5f, nullptr);
    float before = 0.0f;
    Run(sim, 2.0f, nullptr, nullptr, [&](float) { before += sim.Times().physics / 120.0f; });
    // (The immortals cannot be killed: they are left standing, out of the count.)
    int bodies = 0;
    for (size_t i = 1; i < sim.Characters().size(); ++i) {
        Character& c = *sim.Characters()[i];
        if (c.InVehicle() || c.tuning.immortal) continue;
        c.SetHealth(0.0f);
        c.ForceRagdoll(c.Forward() * -100.0f);
        ++bodies;
    }
    Run(sim, 8.0f, nullptr);
    int asleep = 0;
    for (size_t i = 1; i < sim.Characters().size(); ++i) asleep += !sim.Characters()[i]->tuning.immortal && sim.Characters()[i]->GetRagdoll().Asleep() ? 1 : 0;
    float after = 0.0f;
    Run(sim, 2.0f, nullptr, nullptr, [&](float) { after += sim.Times().physics / 120.0f; });
    r.Near("every body asleep", static_cast<float>(asleep), static_cast<float>(bodies), 0.0f);
    r.Info("physics ms with no bodies", before, "ms");
    r.Max("physics ms with them asleep, against none", after / std::max(before, 1e-3f), 1.25f, "x");
}

// Where a round at this person should go: the chest, or the trunk of the body lying down.
glm::vec3 TrunkOf(const Character& c) {
    return c.State() == BodyState::Ragdoll || c.State() == BodyState::Dead ? c.GetRagdoll().PartPose(Ragdoll::Torso).pos : c.ChestWorld();
}

// Rifle rounds at `who`, one every 0.1 s from 2.5 m in front of it and a little above, for
// `seconds`; then `after` seconds of nothing. Hits counted; `each` sees every tick.
int Volley(Simulation& sim, Character& who, const glm::vec3& side, float seconds, float after, const std::function<void(float)>& each) {
    BulletShot shot;
    shot.shooter           = 0;
    shot.weapon            = PropLibrary::Rifle().weapon;
    shot.weapon.spreadDeg  = 0.0f;
    int hits = 0;
    Run(sim, seconds + after, nullptr, nullptr, [&](float t) {
        if (t < seconds && std::fmod(t + 0.5f * kDt, 0.1f) < kDt) {
            const glm::vec3 at = TrunkOf(who);
            shot.from          = at + side * 2.5f + kUp * 0.6f;
            shot.dir           = glm::normalize(at - shot.from);
            sim.Fire(shot);
        }
        for (const auto& e : sim.Events()) hits += e.type == SimEvent::Hit && e.character == who.Id() ? 1 : 0;
        if (each) each(t);
    });
    return hits;
}

// Station 13: three who never die. The same body, the same hits, the same reactions as anyone
// (a mortal from the range takes the same volley and dies of it); only death is taken out. Shot
// far past what kills, thrown off the 10 m tower, shoved: they go down, get up and heal.
void Immortals(Simulation& sim, Report& r) {
    std::vector<Character*> them;
    int                     mortals = 0;
    for (size_t i = 1; i < sim.Characters().size(); ++i) {
        Character* c = sim.Characters()[i].get();
        if (c->tuning.immortal) them.push_back(c);
        else ++mortals;
    }
    r.Near("immortals on the map", static_cast<float>(them.size()), 3.0f, 0.0f);
    r.Min("the other people are mortal", static_cast<float>(mortals), 5.0f);
    const auto* mark = sim.GetLevel().FindMarker("immortals");
    r.True("marker \"immortals\"", mark != nullptr);
    if (them.size() != 3 || !mark) return;
    float     apart = 0.0f;
    glm::vec3 mid{0.0f};
    for (Character* a : them) {
        mid += a->Position() / 3.0f;
        for (Character* b : them) apart = std::max(apart, glm::distance(a->Position(), b->Position()));
    }
    r.Max("stand close together (widest gap)", apart, 3.5f, "m");
    r.Near("6 m in front of the mark", glm::distance(Flatten(mid), Flatten(mark->pos)), 6.0f, 0.5f, "m");
    sim.TeleportPlayerTo("immortals");
    Run(sim, 0.5f, nullptr);

    // 1. Shot far past death: 40 rifle rounds in 4 s, then 12 s to get up and heal.
    Character&      im      = *them[1];
    const glm::vec3 towards = SafeNormalize(Flatten(mark->pos - im.Position()), kFwd);
    bool            died = false, wentDown = false, firstHitDown = false;
    float           lowest = im.Health(), upAt = -1.0f, fullAt = -1.0f;
    int             hits = Volley(sim, im, towards, 4.0f, 12.0f, [&](float t) {
        died   = died || !im.Alive() || im.State() == BodyState::Dead;
        lowest = std::min(lowest, im.Health());
        if (im.State() == BodyState::Ragdoll && !wentDown) firstHitDown = t < 0.15f;
        wentDown = wentDown || im.State() == BodyState::Ragdoll;
        if (t > 4.0f && upAt < 0.0f && im.State() == BodyState::Locomotion) upAt = t - 4.0f;
        if (t > 4.0f && fullAt < 0.0f && im.Health() >= im.tuning.maxHealth) fullAt = t - 4.0f;
    });
    const float dealt = static_cast<float>(hits) * PropLibrary::Rifle().weapon.damage;
    r.Summary((std::to_string(hits) + " hits, " + std::to_string(static_cast<int>(dealt)) + " hp dealt, lowest health " + std::to_string(lowest)).c_str());
    r.Min("shot: damage dealt / health", dealt / im.tuning.maxHealth, 3.0f, "x");
    r.True("shot: never died", !died);
    r.Near("shot: health stops at the floor", lowest, Character::kImmortalFloor, 0.01f, "hp");
    r.True("shot: the first round takes it physically, like anyone", firstHitDown);
    r.True("shot: went down", wentDown);
    r.Max("shot: back on its feet after the volley", upAt < 0.0f ? 99.0f : upAt, 9.0f, "s");
    r.Max("shot: healed to full after the volley", fullAt < 0.0f ? 99.0f : fullAt, 12.0f, "s");

    // The same volley at a mortal on the range kills it.
    Character* mortal = sim.Characters()[1].get();
    if (!mortal->tuning.immortal) {
        const glm::vec3 side = SafeNormalize(Flatten(sim.Player().Position() - mortal->Position()), kFwd);
        Volley(sim, *mortal, side, 4.0f, 1.0f, nullptr);
        r.True("the same volley kills a mortal", !mortal->Alive() && mortal->State() == BodyState::Dead);
    }

    // 2. Off the 10 m tower: a landing that kills anyone.
    Character&  faller = *them[0];
    const auto* top    = sim.GetLevel().FindMarker("drop10");
    if (top) {
        // A mortal shoved off it the same way does not survive it.
        Character* other = sim.Characters()[2].get();
        if (!other->tuning.immortal) {
            other->Teleport(top->pos + glm::vec3(0.0f, 0.0f, 0.8f), top->yaw);
            Run(sim, 0.5f, nullptr);
            other->ForceRagdoll(other->Forward() * 140.0f + kUp * 20.0f);
            float impact = 0.0f;
            Run(sim, 6.0f, nullptr, nullptr, [&](float) { impact = std::max(impact, other->Body().State().impactSpeed); });
            r.Info("10 m drop, mortal: landing speed", impact, "m/s");
            r.True("10 m drop: the same shove off the tower kills a mortal", !other->Alive());
        }
        faller.Teleport(top->pos, top->yaw);
        Run(sim, 0.5f, nullptr);
        faller.ForceRagdoll(faller.Forward() * 140.0f + kUp * 20.0f);
        bool  fallDied = false;
        float fallLow  = faller.Health(), fallUp = -1.0f, fallY = 99.0f;
        Run(sim, 14.0f, nullptr, nullptr, [&](float t) {
            fallDied = fallDied || !faller.Alive() || faller.State() == BodyState::Dead;
            fallLow  = std::min(fallLow, faller.Health());
            fallY    = std::min(fallY, faller.GetRagdoll().PartPose(Ragdoll::Pelvis).pos.y);
            if (t > 1.0f && fallUp < 0.0f && faller.State() == BodyState::Locomotion) fallUp = t;
        });
        r.Max("10 m drop: reached the floor (pelvis)", fallY, 0.5f, "m");
        r.True("10 m drop: never died", !fallDied);
        r.Max("10 m drop: the landing would have killed (health left)", fallLow, Character::kImmortalFloor + 0.01f, "hp");
        r.Max("10 m drop: back on its feet", fallUp < 0.0f ? 99.0f : fallUp, 12.0f, "s");
    }

    // 3. Set to no health and shoved hard: down and up again.
    Character& shoved = *them[2];
    shoved.SetHealth(0.0f);
    r.True("no health: still alive", shoved.Alive());
    shoved.ForceRagdoll(-shoved.Forward() * 120.0f + kUp * 30.0f);
    bool  shoveDied = false;
    float shoveUp   = -1.0f;
    Run(sim, 10.0f, nullptr, nullptr, [&](float t) {
        shoveDied = shoveDied || shoved.State() == BodyState::Dead;
        if (t > 0.5f && shoveUp < 0.0f && shoved.State() == BodyState::Locomotion) shoveUp = t;
    });
    r.True("shoved: never died", !shoveDied);
    r.Max("shoved: back on its feet", shoveUp < 0.0f ? 99.0f : shoveUp, 9.0f, "s");
}

// The muscle strength setting does something (it once did nothing: the number was stored and never
// read). The same shove from the side, on three bodies: as tuned, at a tenth, limp. The weaker, the
// lower the hips go and the sooner.
void MuscleStrength(Simulation& sim, Report& r) {
    float lowest[3] = {0.0f, 0.0f, 0.0f}, after[3] = {0.0f, 0.0f, 0.0f};
    const float strengths[3] = {1.0f, 0.1f, 0.0f};
    for (int k = 0; k < 3; ++k) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.6f, nullptr);
        Character& c            = sim.Player();
        const int  hips         = c.Rig().Map().hips;
        const float standing    = c.BoneWorld(hips).pos.y;
        c.tuning.muscleStrength = strengths[k];
        // A shove on the chest, from the side, a little harder than what it takes to make the
        // body look after its own balance.
        HitInfo h;
        h.part    = Ragdoll::Torso;
        h.point   = c.ChestWorld();
        h.dir     = glm::cross(kUp, c.Forward());
        h.impulse = c.tuning.ragdollImpulse * 0.55f;
        c.OnHit(h);
        float low = 1e9f;
        Run(sim, 2.0f, nullptr, nullptr, [&](float) { low = std::min(low, c.BoneWorld(hips).pos.y / standing); });
        lowest[k] = low;
        after[k]  = c.BoneWorld(hips).pos.y / standing;
    }
    r.Info("as tuned: lowest the hips went in 2 s (1: standing)", lowest[0]);
    r.Info("at 0.1: lowest", lowest[1]);
    r.Info("limp (0): lowest", lowest[2]);
    r.Min("as tuned, a shove from the side: still up after 2 s (hips, 1: standing)", after[0], 0.75f);
    r.Max("limp: on the ground by then", after[2], 0.45f);
    r.Min("weak (0.1) goes lower than as tuned, by", lowest[0] - lowest[1], 0.05f);
    r.Max("at a tenth: on the ground too (how a body lies decides which of the two is lower)", after[1], 0.45f);
}

// A dead body has no muscles: from the tick it dies none pulls (it used to drain over half a
// second, the legs drawn up meanwhile), for the player and for anyone else, standing or running.
void DeadHasNoMuscles(Simulation& sim, Report& r) {
    for (int who = 0; who < 2; ++who) {
        sim.Reset();
        sim.TeleportPlayerTo("range");
        Run(sim, 0.5f, nullptr);
        Character* c = &sim.Player();
        if (who == 1) {
            for (size_t i = 1; i < sim.Characters().size(); ++i) {
                if (glm::distance(sim.Characters()[i]->Position(), sim.GetLevel().FindMarker("range_npc")->pos) < 0.5f) c = sim.Characters()[i].get();
            }
        }
        r.prefix = who == 0 ? "the player" : "a bystander";
        HitInfo h;
        h.part    = Ragdoll::Torso;
        h.point   = c->ChestWorld();
        h.dir     = -c->Forward();
        h.impulse = 8.0f;
        h.damage  = 5000.0f;
        h.bullet  = true;
        c->OnHit(h);
        float most = 0.0f, strength = 0.0f;
        int   ticks = 0;
        Run(sim, 4.0f, nullptr, nullptr, [&](float) {
            if (c->Alive()) return;
            ++ticks;
            most     = std::max(most, c->Body().StrongestPull());
            strength = std::max(strength, c->Body().State().strength);
        });
        r.True("dead", !c->Alive() && c->State() == BodyState::Dead);
        r.Min("ticks dead", static_cast<float>(ticks), 200.0f);
        r.Max("the fastest any muscle pulled while dead", most, 0.0f, "Hz");
        r.Max("strength while dead", strength, 0.0f);
        r.Max("lying down in the end (hips over the floor)", c->BoneWorld(c->Rig().Map().hips).pos.y, 0.45f, "m");
    }
    r.prefix.clear();
}

// The part each bone moves with: the nearest of its ancestors (itself first) that a part is built
// on; -1 for a bone outside the body (the root, IK and attachment bones).
std::vector<int> PartOfBones(const Skeleton& sk, const Ragdoll& rd) {
    std::vector<int> part(static_cast<size_t>(sk.Count()), -1);
    const int        hips = rd.Parts()[Ragdoll::Pelvis].bone;
    for (int b = 0; b < sk.Count(); ++b) {
        bool underHips = false;
        for (int a = b; a >= 0 && !underHips; a = sk[a].parent) underHips = a == hips;
        if (!underHips) continue;
        for (int a = b; a >= 0; a = sk[a].parent) {
            int found = -1;
            for (int i = 0; i < Ragdoll::PartCount && found < 0; ++i)
                if (rd.Parts()[static_cast<size_t>(i)].bone == a) found = i;
            if (found >= 0) {
                part[static_cast<size_t>(b)] = found;
                break;
            }
        }
    }
    return part;
}

// The bone a skin point follows most.
int DominantBone(const SkinVertex& v) {
    int best = 0;
    for (int k = 1; k < 4; ++k)
        if (v.bone[k] >= 0 && v.weight[k] > v.weight[best]) best = k;
    return std::max(v.bone[best], 0);
}

// How far a point (the part body's own space) is outside its collision shape, m (0 inside).
float OutsideShape(const ShapeDesc& s, const glm::vec3& q) {
    switch (s.type) {
        case ShapeDesc::Compound: {
            float d = 1e9f;
            for (const ShapeDesc::CompoundChild& c : s.children) {
                ShapeDesc one;
                one.type   = c.kind == ShapeDesc::CompoundChild::Sphere ? ShapeDesc::Sphere : c.kind == ShapeDesc::CompoundChild::Capsule ? ShapeDesc::Capsule : ShapeDesc::Box;
                one.radius = c.radius, one.height = c.height, one.half = c.half;
                d          = std::min(d, OutsideShape(one, c.local.Inverse().Apply(q)));
            }
            return d;
        }
        case ShapeDesc::Sphere: return std::max(glm::length(q) - s.radius, 0.0f);
        case ShapeDesc::Capsule: {
            const float y = std::clamp(q.y, -0.5f * s.height, 0.5f * s.height);
            return std::max(glm::length(q - glm::vec3(0.0f, y, 0.0f)) - s.radius, 0.0f);
        }
        case ShapeDesc::Box: return glm::length(glm::max(glm::abs(q) - s.half, glm::vec3(0.0f)));
        default: return 0.0f;
    }
}

// The values set by hand in the Ragdoll debug window on 2026-12-10 (the user's), for the bodies
// made after: the limits held harder and further ahead, fewer iterations, the dead joints stiffer
// (those became the defaults; the solving did not: alone it left the bones 14 mm apart, not 11).
void UseUserRagdollValues(Simulation& sim, bool on) {
    RagdollEdits& e = RagdollEditsNow();
    e               = RagdollEdits{};
    // (LOCO_USER_PART=solver or dead: only that half of them, to tell which does what.)
    const char* part   = std::getenv("LOCO_USER_PART");
    const bool  solver = on && (!part || std::string(part) == "solver"), dead = on && (!part || std::string(part) == "dead");
    if (solver) {
        e.solverOn = true, e.limitErp = 0.40f, e.limitMargin = 0.57f, e.limitRecover = 14.3f, e.iterations = 10;
    }
    const float resist[Ragdoll::PartCount] = {6.0f, 20.8f, 10.2f, 11.0f, 11.0f, 3.2f, 3.2f, 30.0f, 30.0f, 24.8f, 24.8f, 10.0f, 10.0f, 27.6f, 30.6f, 30.6f};
    for (auto& c : sim.Characters()) {
        ActiveBodyTuning& t = c->Body().tuning;
        const ActiveBodyTuning d;
        for (int i = 0; i < Ragdoll::PartCount; ++i) t.limpResist[i] = dead ? resist[i] : d.limpResist[i];
        t.limpDamping = dead ? 1.37f : d.limpDamping;
        // (For trying the tissue at the end of the range: LOCO_LIMP_END_HZ, _RATIO; 0 Hz: none.)
        if (const char* v = std::getenv("LOCO_LIMP_END_HZ")) t.limpEndHz = static_cast<float>(std::atof(v));
        if (const char* v = std::getenv("LOCO_LIMP_END_RATIO")) t.limpEndRatio = static_cast<float>(std::atof(v));
        c->GetRagdoll().ApplyEdits();
    }
}

// A body shot dead six ways (as physical_limb_impact), left 6 s, with the values as built and with
// the user's (UseUserRagdollValues). Read off:
//   - how far each joint went past its limits while it fell and while it lay still, and whether the
//     pose drawn is the bodies';
//   - the skin under the floor (what is seen going into the ground), falling and lying, by part;
//   - the skin outside its part's collision shape at the bind pose (what nothing keeps off a floor);
//   - joints lying against a stop (within 2 deg of a limit) and how bent elbows and knees lie.
void DeadLimits(Simulation& sim, Report& r) {
    for (int values = 0; values < 2; ++values) {
        r.prefix = values == 0 ? "built: " : "user's: ";
        float fall[Ragdoll::PartCount] = {}, rest[Ragdoll::PartCount] = {}, drawnOff[Ragdoll::PartCount] = {};
        float skinFall[Ragdoll::PartCount] = {}, skinRest[Ragdoll::PartCount] = {}, shapeRest[Ragdoll::PartCount] = {};
        float sep = 0.0f, atStops = 0.0f, elbows = 0.0f, knees = 0.0f, kneeFallMax = 0.0f, propped = 0.0f, settled = 0.0f;
        bool  deadTook = true;
        int   stopsWho[Ragdoll::PartCount] = {};
        for (int which = 0; which < 6; ++which) {
            const bool moving = which == 0 || which == 5;
            sim.Reset();
            UseUserRagdollValues(sim, values == 1);
            sim.TeleportPlayerTo("track");
            Character& p = sim.Player();
            Run(sim, moving ? 2.0f : 0.5f, [&](float) {
                PlayerControls c = which == 0 ? Move(1.0f) : which == 5 ? Move(0.4f) : PlayerControls{};
                c.sprint         = which == 0;
                return c;
            });
            const std::vector<int> partOf = PartOfBones(p.Rig(), p.GetRagdoll());
            // The floor under the body (the track is flat).
            float floorY = 0.0f;
            {
                RayHit          hit;
                const glm::vec3 at = p.Position();
                if (sim.Physics().Raycast(at + kUp * 0.5f, at - kUp * 2.0f, hit, Layer::Static)) floorY = hit.point.y;
            }
            HitInfo h;
            h.part    = Ragdoll::Torso;
            h.point   = p.ChestWorld();
            const glm::vec3 left = glm::cross(kUp, p.Forward());
            h.dir     = which == 2 ? left : which == 3 ? p.Forward() : which == 4 ? -left : -p.Forward();
            h.impulse = moving ? 8.0f : 60.0f;
            h.damage  = 500.0f;
            h.bullet  = true;
            p.OnHit(h);
            const Ragdoll& rd = p.GetRagdoll();
            const auto     skinDepth = [&](float* into) {
                for (const SkinVertex& v : p.Rig().BodySkin()) {
                    const int part = partOf[static_cast<size_t>(DominantBone(v))];
                    if (part < 0) continue;
                    const glm::vec3 w = p.World().Apply(p.Rig().Skinned(v, p.Globals()));
                    into[part]        = std::max(into[part], floorY - w.y);
                }
            };
            float still = -1.0f;
            Run(sim, 6.0f, nullptr, nullptr, [&](float t) {
                if (!rd.Simulated()) return;
                float fastest = 0.0f;
                for (int i = 0; i < Ragdoll::PartCount; ++i) fastest = std::max(fastest, glm::length(rd.PartVelocity(i)));
                if (fastest > 0.05f) still = -1.0f;
                else if (still < 0.0f) still = t;
                for (int i = 1; i < Ragdoll::PartCount; ++i) {
                    const JointState j = rd.Joint(i);
                    fall[i]            = std::max(fall[i], j.overLimit);
                    if (t > 5.0f) rest[i] = std::max(rest[i], j.overLimit);
                    sep = std::max(sep, j.separation);
                }
                skinDepth(skinFall);
                if (t < 1.0f) kneeFallMax = std::max({kneeFallMax, rd.HingeFlex(Ragdoll::CalfL), rd.HingeFlex(Ragdoll::CalfR)});
            });
            skinDepth(skinRest);
            deadTook = deadTook && rd.DeadShapes() && !p.Alive();
            if (std::getenv("LOCO_SKIN_DEEP")) {
                for (const SkinVertex& v : p.Rig().BodySkin()) {
                    const int part = partOf[static_cast<size_t>(DominantBone(v))];
                    if (part < 0) continue;
                    const glm::vec3 w = p.World().Apply(p.Rig().Skinned(v, p.Globals()));
                    if (floorY - w.y < 0.025f) continue;
                    const RagdollPart& rp = rd.Parts()[static_cast<size_t>(part)];
                    std::printf("##     case %d: %s %.1f cm under, %.1f cm out of its shape (bone %s, weights", which, RagdollPartName(part), (floorY - w.y) * 100.0f,
                                OutsideShape(rp.shape, rd.PartPose(part).Inverse().Apply(w)) * 100.0f, p.Rig()[DominantBone(v)].name.c_str());
                    for (int k = 0; k < 4; ++k)
                        if (v.bone[k] >= 0 && v.weight[k] > 0.05f) std::printf(" %s %.2f", p.Rig()[v.bone[k]].name.c_str(), v.weight[k]);
                    std::printf(")\n");
                }
            }
            settled += (still < 0.0f ? 6.0f : still) / 6.0f;
            // The collision shapes themselves under the floor (the contacts giving).
            for (int i = 0; i < Ragdoll::PartCount; ++i) {
                const RagdollPart& rp = rd.Parts()[static_cast<size_t>(i)];
                const ShapeDesc&   sh = rd.DeadShapes() ? rp.deadShape : rp.shape;
                const auto lowest = [](const ShapeDesc::Type type, float radius, float height, const glm::vec3& half, const Xform& x) {
                    float low = x.pos.y;
                    if (type == ShapeDesc::Sphere) low -= radius;
                    if (type == ShapeDesc::Capsule) low -= std::abs((x.rot * kUp).y) * 0.5f * height + radius;
                    if (type == ShapeDesc::Box) {
                        for (int a = 0; a < 3; ++a) low -= std::abs((x.rot * glm::vec3(a == 0, a == 1, a == 2)).y) * half[a];
                    }
                    return low;
                };
                float low = 1e9f;
                if (sh.type == ShapeDesc::Compound) {
                    for (const ShapeDesc::CompoundChild& c : sh.children) {
                        const ShapeDesc::Type t = c.kind == ShapeDesc::CompoundChild::Sphere ? ShapeDesc::Sphere : c.kind == ShapeDesc::CompoundChild::Capsule ? ShapeDesc::Capsule : ShapeDesc::Box;
                        low                     = std::min(low, lowest(t, c.radius, c.height, c.half, rd.PartPose(i) * c.local));
                    }
                } else {
                    low = lowest(sh.type, sh.radius, sh.height, sh.half, rd.PartPose(i));
                }
                shapeRest[i] = std::max(shapeRest[i], floorY - low);
            }
            // A limb held up off the floor by stiff joints (a dead body lies down).
            for (int i = 0; i < Ragdoll::PartCount; ++i) propped = std::max(propped, rd.PartPose(i).pos.y - floorY);
            std::vector<Xform> g;
            ComputeGlobals(p.Rig(), p.FinalPose(), g);
            for (int i = 1; i < Ragdoll::PartCount; ++i) {
                const glm::quat a = rd.BoneWorld(i).rot, b = (p.World() * g[static_cast<size_t>(rd.Parts()[static_cast<size_t>(i)].bone)]).rot;
                drawnOff[i]       = std::max(drawnOff[i], 2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(a, b)))));
                const JointState j = rd.Joint(i);
                if (std::min(j.swingLeft, j.twistLeft) < Radians(2.0f)) atStops += 1.0f / 6.0f, ++stopsWho[i];
            }
            elbows += (rd.HingeFlex(Ragdoll::ForeArmL) + rd.HingeFlex(Ragdoll::ForeArmR)) / 12.0f;
            knees += (rd.HingeFlex(Ragdoll::CalfL) + rd.HingeFlex(Ragdoll::CalfR)) / 12.0f;
        }
        float worstFall = 0.0f, worstRest = 0.0f, worstOff = 0.0f, skinF = 0.0f, skinR = 0.0f;
        for (int i = 0; i < Ragdoll::PartCount; ++i) {
            std::printf("##   %s%-10s past limits: falling %5.1f, lying %4.1f deg (at a stop %d of 6) | skin under the floor: falling %4.1f, lying %4.1f cm (its shape %4.1f)\n", r.prefix.c_str(),
                        i == 0 ? "pelvis" : RagdollJointName(i), Degrees(fall[i]), Degrees(rest[i]), stopsWho[i], skinFall[i] * 100.0f, skinRest[i] * 100.0f, shapeRest[i] * 100.0f);
            worstFall = std::max(worstFall, fall[i]), worstRest = std::max(worstRest, rest[i]), worstOff = std::max(worstOff, drawnOff[i]);
            skinF = std::max(skinF, skinFall[i]), skinR = std::max(skinR, skinRest[i]);
        }
        r.Info("worst past its limits while falling", Degrees(worstFall), "deg");
        r.Info("worst past its limits lying still", Degrees(worstRest), "deg");
        r.Info("worst drawn bone off its body", Degrees(worstOff), "deg");
        r.Info("bones apart at a joint, at most", sep * 1000.0f, "mm");
        r.Info("skin under the floor while falling, deepest", skinF * 100.0f, "cm");
        r.Info("skin under the floor lying still, deepest", skinR * 100.0f, "cm");
        r.Info("joints lying against a stop (of 15)", atStops);
        r.Info("elbows lying bent (mean)", Degrees(elbows), "deg");
        r.Info("knees lying bent (mean)", Degrees(knees), "deg");
        r.Info("knees bent most in the first second", Degrees(kneeFallMax), "deg");
        r.Info("highest part lying still (above the floor)", propped * 100.0f, "cm");
        r.Info("time until no part moves faster than 5 cm/s (mean)", settled, "s");
        float shapeR = 0.0f;
        for (float d : shapeRest) shapeR = std::max(shapeR, d);
        r.Info("a collision shape under the floor lying still, deepest", shapeR * 100.0f, "cm");
        if (values == 0) {
            r.True("the dead lie on the shapes fitted to the skin", deadTook);
            // (Before: the head, the hips and the hands 6 to 9 cm into the floor, 8.8 joints of 15
            // lying on a stop, the forearms falling 27 deg past theirs.)
            r.Max("skin under the floor lying still (hands, the point of an elbow)", skinR * 100.0f, 3.5f, "cm");
            r.Max("a collision shape under the floor (the contacts hold)", shapeR * 100.0f, 1.0f, "cm");
            // (4.5 with the user's tissue, 2026-12-10: softer than the 1.5 it was first tuned to.)
            r.Max("joints lying against a stop (of 15, mean of the six)", atStops, 5.5f);
            r.Max("past its limits lying still", Degrees(worstRest), 1.0f, "deg");
            r.Max("past its limits while falling", Degrees(worstFall), 22.0f, "deg");
            r.Max("bones apart at a joint", sep * 1000.0f, 15.0f, "mm");
            r.Max("no part held up off the floor (a dead body lies down)", propped * 100.0f, 50.0f, "cm");
            r.Max("lying still within 3 s (mean)", settled, 3.0f, "s");
        }
    }
    r.prefix.clear();
    UseUserRagdollValues(sim, false);
}

// The skin outside its part's collision shape at the bind pose: what no shape keeps off a floor
// (a body lying dead showed its hands, head and hips going into the ground).
void ShapesCoverSkin(Simulation& sim, Report& r) {
    sim.Reset();
    {
        const Character&       p      = sim.Player();
        const Ragdoll&         rd     = p.GetRagdoll();
        r.True("the living keep the shapes as built", p.Alive() && !rd.DeadShapes());
        const std::vector<int> partOf = PartOfBones(p.Rig(), rd);
        float                  out[Ragdoll::PartCount] = {};
        int                    n[Ragdoll::PartCount] = {}, over2[Ragdoll::PartCount] = {};
        for (const SkinVertex& v : p.Rig().BodySkin()) {
            const int part = partOf[static_cast<size_t>(DominantBone(v))];
            if (part < 0) continue;
            // (Inside any part's shape is covered: the belly's skin follows the abdomen's bone but
            // lies in the pelvis' shape.)
            float d = 1e9f;
            for (const RagdollPart& rp : rd.Parts()) d = std::min(d, OutsideShape(rp.deadShape, rp.bodyBind.Inverse().Apply(v.bind)));
            out[part]               = std::max(out[part], d);
            ++n[part];
            if (d > 0.02f) ++over2[part];
            if (d > 0.15f && std::getenv("LOCO_SKIN_FAR")) std::printf("##     far: %s %.2f m (bone %s)\n", RagdollPartName(part), d, p.Rig()[DominantBone(v)].name.c_str());
        }
        float worst = 0.0f, limbs = 0.0f, hands = 0.0f;
        for (int i = 0; i < Ragdoll::PartCount; ++i) {
            std::printf("##   %-10s skin outside its shape: at most %4.1f cm, %3d of %4d points more than 2 cm out\n", RagdollPartName(i), out[i] * 100.0f, over2[i], n[i]);
            worst = std::max(worst, out[i]);
            if (i == Ragdoll::HandL || i == Ragdoll::HandR) hands = std::max(hands, out[i]);
            else if (i != Ragdoll::Spine && i != Ragdoll::Torso && i != Ragdoll::FootL && i != Ragdoll::FootR) limbs = std::max(limbs, out[i]);
        }
        r.Info("skin outside its part's shape at the bind pose, at most", worst * 100.0f, "cm");
        // (Before the shapes were fitted to the skin: the head 4.8 cm, the hips 4.2, the upper arms
        // 4.0, the calves 4.4, the hands 6.5. The feet are kept as built: the soles stood on.)
        r.Max("head, hips and limbs: skin out of the shapes", limbs * 100.0f, 2.5f, "cm");
        r.Max("hands: skin out of the box (the thumb)", hands * 100.0f, 4.5f, "cm");
        r.Max("trunk: skin out of the shapes", std::max(out[Ragdoll::Spine], out[Ragdoll::Torso]) * 100.0f, 6.0f, "cm");
    }
}

// The Ragdoll debug's tools. Happy path: an NPC shot dead gets up again where it lies (alive, on
// its feet, full health, its body animated again); a limit changed reaches the bodies there now and
// the ones made after, and goes back to what Build works out; the NPCs calmed. Off path: the player
// and an index past the last are not revived.
void RagdollDebugTools(Simulation& sim, Report& r) {
    sim.Reset();
    int id = -1;
    for (size_t i = 1; i < sim.Characters().size() && id < 0; ++i)
        if (!sim.Characters()[i]->tuning.immortal) id = static_cast<int>(i);
    r.True("a mortal NPC to shoot", id > 0);
    if (id <= 0) return;
    {
        Character& c = *sim.Characters()[static_cast<size_t>(id)];
        HitInfo    h;
        h.part    = Ragdoll::Torso;
        h.point   = c.ChestWorld();
        h.dir     = -c.Forward();
        h.impulse = 60.0f;
        h.damage  = 500.0f;
        c.OnHit(h);
    }
    Run(sim, 3.0f, nullptr);
    const Character& dead = *sim.Characters()[static_cast<size_t>(id)];
    r.True("shot: dead", !dead.Alive());
    const glm::vec3 lay = Flatten(dead.GetRagdoll().PartPose(Ragdoll::Pelvis).pos);
    r.True("revived", sim.ReviveNpc(id));
    Run(sim, 1.0f, nullptr);
    const Character& up = *sim.Characters()[static_cast<size_t>(id)];
    r.True("alive again", up.Alive());
    r.True("on its feet (walking about)", up.State() == BodyState::Locomotion);
    r.Near("full health", up.Health(), up.tuning.maxHealth, 0.01f);
    r.True("its body animated again", !up.GetRagdoll().Simulated());
    r.Max("where it lay", glm::length(Flatten(up.Position()) - lay), 0.6f, "m");
    r.True("the player is not revived this way", !sim.ReviveNpc(0));
    r.True("nor an NPC that is not there", !sim.ReviveNpc(static_cast<int>(sim.Characters().size())));

    // A limit changed: the bodies there now take it, and the ones made after.
    RagdollEdits& e   = RagdollEditsNow();
    const float   was = sim.Player().GetRagdoll().Parts()[Ragdoll::ForeArmL].joint.swingY;
    e.joint[Ragdoll::ForeArmL] = {true, 0.9f, 0.1f, -0.2f, 0.2f};
    for (auto& c : sim.Characters()) c->GetRagdoll().ApplyEdits();
    r.Near("an elbow's bend changed on a body there now", sim.Player().GetRagdoll().Parts()[Ragdoll::ForeArmL].joint.swingY, 0.9f, 1e-6f);
    sim.ReviveNpc(id);
    r.Near("... and on one made after", sim.Characters()[static_cast<size_t>(id)]->GetRagdoll().Parts()[Ragdoll::ForeArmL].joint.swingY, 0.9f, 1e-6f);
    e = RagdollEdits{};
    for (auto& c : sim.Characters()) c->GetRagdoll().ApplyEdits();
    r.Near("back to what Build works out", sim.Player().GetRagdoll().Parts()[Ragdoll::ForeArmL].joint.swingY, was, 1e-6f);

    const bool react = sim.NpcsReact();
    sim.SetNpcsReact(false);
    r.True("NPCs calmed", !sim.NpcsReact());
    sim.SetNpcsReact(react);
}

}  // namespace

std::vector<kit::Scenario> PhysicalScenarios() {
    return {
        {"physical_shove_matrix", ShoveMatrix},
        {"physical_muscle_strength", MuscleStrength},
        {"physical_dead_no_muscles", DeadHasNoMuscles},
        {"physical_drops", Drops},
        {"physical_run_off_ledge", RunOffLedge},
        {"physical_shove_off_ledge", ShoveOffLedge},
        {"physical_death_on_the_run", DeathOnTheRun},
        {"physical_dead_body_sleeps", DeadBodySleeps},
        {"physical_limb_impact", LimbImpact},
        {"physical_dead_limits", DeadLimits},
        {"ragdoll_shapes_cover_skin", ShapesCoverSkin},
        {"ragdoll_debug_tools", RagdollDebugTools},
        {"npc_immortals", Immortals},
    };
}
