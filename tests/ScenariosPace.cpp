// The pace the legs move at when the way changes sharply: a body that plays its clip slowly (as if
// in slow motion) while the capsule goes on at speed is what a player sees as "the animation
// playing too slowly" after a sharp turn or a reversal.
//   e2e   anim_pace   W then S, A then D, W then D (a right angle), at a walk, a jog and a sprint,
//                     each played with the blend and with motion matching. The legs' pace (how fast
//                     the thighs and calves swing against the pelvis, deg/s) is measured against the
//                     same gait's steady pace; a stretch of a quarter of a second or more under half
//                     of it while the stick is held over is a slow stretch. Printed: each case's
//                     slow stretches, the longest, the clip and the play rate then.
//   LOCO_PACE_TRACE=1 prints every tick of each case (time, speed, rate, leg pace, clip).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>

#include "TestKit.h"

using namespace kit;
using namespace loco;

namespace {

PlayerControls Paced(PlayerControls c, int gait) {  // 0 walk, 1 jog, 2 sprint
    c.walk   = gait == 0;
    c.sprint = gait == 2;
    return c;
}

const char* kGait[3] = {"walking", "jogging", "sprinting"};

// The legs' swing against the pelvis this tick, deg/s (thighs and calves, both sides, summed).
struct LegPace {
    std::vector<glm::quat> was;
    bool                   have = false;
    float Step(const Character& c, float dt) {
        const Skeleton&  sk = c.Skel();
        const auto&      m  = sk.Map();
        const auto&      g  = c.Globals();
        const int        joints[4] = {m.thigh[0], m.thigh[1], m.calf[0], m.calf[1]};
        std::vector<glm::quat> now;
        for (int j : joints) {
            const int parent = sk[j].parent;
            now.push_back(glm::normalize(glm::conjugate(g[static_cast<size_t>(parent)].rot) * g[static_cast<size_t>(j)].rot));
        }
        float sum = 0.0f;
        if (have) {
            for (size_t i = 0; i < now.size(); ++i) {
                glm::quat d = glm::normalize(glm::conjugate(was[i]) * now[i]);
                sum += Degrees(2.0f * std::acos(std::clamp(std::abs(d.w), 0.0f, 1.0f))) / std::max(dt, 1e-4f);
            }
        }
        was  = now;
        have = true;
        return sum;
    }
};

struct Tick {
    float       t, speed, rate, pace;
    bool        held;  // the stick held over (not let go)
    std::string clip;
};

std::vector<Tick> Play(Simulation& sim, bool matched, float seconds, const std::function<PlayerControls(float)>& input) {
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Character& p             = sim.Player();
    p.tuning.motionMatching  = matched;
    Run(sim, 0.6f, nullptr);
    LegPace           legs;
    std::vector<Tick> out;
    for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) {
        const float          t = static_cast<float>(i) * kDt;
        const PlayerControls c = input(t);
        sim.Step(c, kDt);
        Character&  q = sim.Player();
        const auto& d = q.Debug();
        std::string clip = d.clipName;
        if (matched && d.match.on) clip = d.match.clip;
        out.push_back({t, glm::length(Flatten(q.Velocity())), d.playRate, legs.Step(q, kDt), glm::length(c.move) > 0.5f, clip});
    }
    return out;
}

void Pace(Simulation& sim, Report& r) {
    static const bool trace = [] {
        const char* v = std::getenv("LOCO_PACE_TRACE");
        return v && v[0] == '1';
    }();
    for (int mode = 0; mode < 2; ++mode) {
        const bool matched = mode == 1;
        for (int gait = 0; gait < 3; ++gait) {
            // The gait's own pace: straight ahead, steady.
            const std::vector<Tick> steady = Play(sim, matched, 4.0f, [&](float) { return Paced(Move(1.0f), gait); });
            float                   own = 0.0f;
            int                     n   = 0;
            for (const Tick& k : steady) {
                if (k.t > 2.0f) own += k.pace, ++n;
            }
            own /= std::max(n, 1);
            struct Case {
                const char*                          name;
                std::function<PlayerControls(float)> input;
            };
            const Case cases[] = {
                {"w then s", [&](float t) { return Paced(std::fmod(t, 3.0f) < 1.5f ? Move(1.0f) : Move(-1.0f), gait); }},
                {"a then d", [&](float t) { return Paced(std::fmod(t, 3.0f) < 1.5f ? Move(0.0f, -1.0f) : Move(0.0f, 1.0f), gait); }},
                {"w then d", [&](float t) { return Paced(std::fmod(t, 3.0f) < 1.5f ? Move(1.0f) : Move(0.0f, 1.0f), gait); }},
                {"w+a then s+d", [&](float t) { return Paced(std::fmod(t, 3.0f) < 1.5f ? Move(0.707f, -0.707f) : Move(-0.707f, 0.707f), gait); }},
                {"w then s+d", [&](float t) { return Paced(std::fmod(t, 3.0f) < 1.5f ? Move(1.0f) : Move(-0.707f, 0.707f), gait); }},
                {"w and s swapped every 0.6 s", [&](float t) { return Paced(std::fmod(t, 1.2f) < 0.6f ? Move(1.0f) : Move(-1.0f), gait); }},
                {"w held, the camera flicked round", [&](float t) {
                     PlayerControls c = Paced(Move(1.0f), gait);
                     if (std::fmod(t, 3.0f) > 1.5f && std::fmod(t, 3.0f) < 1.65f) c.lookYaw = Radians(180.0f) * kDt / 0.15f;
                     return c;
                 }},
            };
            for (const Case& cs : cases) {
                const std::vector<Tick> ticks = Play(sim, matched, 9.0f, cs.input);
                // Slow stretches: the stick held over, the capsule going, the legs under half their pace.
                int         stretches = 0;
                float       longest = 0.0f, run = 0.0f, worstRate = 9.0f, slowTime = 0.0f;
                std::string worstClip;
                float       worstAt = -1.0f, lowRate = 9.0f;
                for (const Tick& k : ticks) {
                    if (trace) std::printf("##   %s %s %s t %.2f speed %.2f rate %.2f pace %.0f (own %.0f) %s\n", matched ? "mm" : "blend", kGait[gait], cs.name, k.t, k.speed, k.rate, k.pace, own, k.clip.c_str());
                    const bool going = k.t > 1.0f && k.held && k.speed > 0.8f;
                    const bool slow  = going && k.pace < 0.5f * own;
                    if (going) lowRate = std::min(lowRate, k.rate);
                    if (slow) {
                        run += kDt, slowTime += kDt;
                        if (run >= 0.25f && run - kDt < 0.25f) ++stretches;
                        if (run > longest) longest = run, worstRate = k.rate, worstClip = k.clip, worstAt = k.t;
                    } else {
                        run = 0.0f;
                    }
                }
                char name[160];
                std::snprintf(name, sizeof name, "%s, %s, %s: slow stretches (legs under half their pace 0.25 s or more)", matched ? "matched" : "blend", kGait[gait], cs.name);
                r.Info(name, static_cast<float>(stretches));
                std::printf("##     longest %.2f s at %.2f s (clip %s, rate %.2f); slow in all %.2f s; lowest rate going %.2f; own pace %.0f deg/s\n", longest, worstAt, worstClip.c_str(), worstRate,
                            slowTime, lowRate, own);
                std::snprintf(name, sizeof name, "%s, %s, %s: the longest slow stretch", matched ? "matched" : "blend", kGait[gait], cs.name);
                // (Motion matching is how the player moves: it is held to it. The blend, kept behind
                // F7, is measured only.)
                if (matched) r.Max(name, longest, 0.25f, "s");
                else r.Info(name, longest, "s");
            }
        }
    }
}

}  // namespace

std::vector<kit::Scenario> PaceScenarios() { return {{"anim_pace", Pace}}; }
