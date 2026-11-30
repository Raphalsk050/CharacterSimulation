// Physical reactions: shoves from every side and strength, drops from 0.4 to 10 m, a shove at a
// ledge, death on the run. Each scenario drives the player in the REACTIONS station and asserts on
// what the active body did: kept its feet or fell well, landed, got hurt as much as the drop
// deserves, got back up, and never blew up.
#include <algorithm>
#include <cmath>
#include <cstdio>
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
    p.Push(Ragdoll::Torso, p.Forward() * 45.0f, p.ChestWorld());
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
    r.Min("the shot moves the chest", moved, 0.005f, "m");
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

}  // namespace

std::vector<kit::Scenario> PhysicalScenarios() {
    return {
        {"physical_shove_matrix", ShoveMatrix},
        {"physical_drops", Drops},
        {"physical_run_off_ledge", RunOffLedge},
        {"physical_shove_off_ledge", ShoveOffLedge},
        {"physical_death_on_the_run", DeathOnTheRun},
        {"physical_dead_body_sleeps", DeadBodySleeps},
        {"npc_immortals", Immortals},
    };
}
