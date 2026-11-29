// Physical reactions: shoves from every side and strength, drops from 0.4 to 10 m, a shove at a
// ledge, death on the run. Each scenario drives the player in the REACTIONS station and asserts on
// what the active body did: kept its feet or fell well, landed, got hurt as much as the drop
// deserves, got back up, and never blew up.
#include <cmath>
#include <cstdio>
#include <string>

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

}  // namespace

std::vector<kit::Scenario> PhysicalScenarios() {
    return {
        {"physical_shove_matrix", ShoveMatrix},
        {"physical_drops", Drops},
        {"physical_run_off_ledge", RunOffLedge},
        {"physical_shove_off_ledge", ShoveOffLedge},
        {"physical_death_on_the_run", DeathOnTheRun},
    };
}
