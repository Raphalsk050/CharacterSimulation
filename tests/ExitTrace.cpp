//   loco_tests exits [lane|flat ...] [-gait stand|walk|jog] [-hold|-release] [-trace] [-from s] [-to s] [-every n]
//       What the legs do when a climb or a vault hands over to walking and stopping, in numbers.
//       Each case is run the way the game is played (jump at the obstacle; the stick held, or let go
//       as the move starts), and measured from just before the exit. "flat" is the same with no
//       obstacle (jog on open ground, let go): the yardstick.
//         back    furthest a foot travelled backwards over the ground (a planted foot stays, a
//                 swinging one goes forward: backwards is the flick)
//         acc     hardest an ankle was accelerated, m/s2
//         cross   closest the feet came side to side (left minus right, < 0: crossed)
//         slide   distance a foot travelled while the animation had it planted
//         restep  corrective steps taken by a planted foot
//       -trace prints one line per tick.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "TestKit.h"

using namespace kit;

namespace {

struct Tick {
    float       t = 0.0f, actionSpeed = 0.0f, speed = 0.0f;
    bool        trav = false, input = false;
    BodyState   state = BodyState::Locomotion;
    glm::vec3   pos{0.0f}, foot[2]{}, local[2]{}, hips{0.0f};
    float       yaw = 0.0f, contact[2]{};
    bool        locked[2]{};
    int         resteps = 0, switches = 0;
    std::string blend;
};

struct Case {
    std::string lane;
    int         gait = 2;  // 0 stand, 1 walk, 2 jog
    bool        hold = false;
};

const char* kGaitName[] = {"stand", "walk", "jog"};

// The whole run of a case; exitAt is when the move (or, on the flat, the stick) let go.
std::vector<Tick> RunCase(Simulation& sim, const Case& k, float& exitAt, std::string& slot) {
    sim.Reset();
    const bool flat = k.lane == "flat";
    sim.TeleportPlayerTo(flat ? std::string("track") : "trav_" + k.lane + (k.gait == 0 ? "_near" : ""));
    Run(sim, 0.6f, nullptr);
    Character&  c = sim.Player();
    const auto& m = c.Skel().Map();
    const float press   = k.gait == 0 ? 0.0f : k.gait == 1 ? 1.6f : 2.4f;
    bool        pressed = false, was = false;
    const int   before  = c.Traversal().started;
    exitAt              = -1.0f;
    std::vector<Tick> out;
    for (float t = 0.0f; t < 10.0f; t += kDt) {
        PlayerControls in;
        const bool started = c.Traversal().started > before;
        if (flat) {
            if (t < 2.0f && k.gait > 0) in = Move(1.0f);
            if (k.hold) in = Move(1.0f);
            if (exitAt < 0.0f && t >= 2.0f) exitAt = t;
        } else {
            if (k.gait != 0 && (!started || k.hold)) in = Move(1.0f);
            if (k.gait == 0 && k.hold && started) in = Move(1.0f);
            if (!pressed && (k.gait == 0 ? t > 0.25f : 34.0f - c.Position().z <= press)) in.jump = pressed = true;
        }
        in.walk = k.gait == 1;
        sim.Step(in, kDt);
        const bool active = c.Traversal().active;
        if (active) slot = c.Traversal().slot;
        if (was && !active && exitAt < 0.0f) exitAt = t;
        was = active;
        Tick s;
        s.t     = t;
        s.trav  = active;
        s.input = glm::length(in.move) > 0.1f;
        s.state = c.State();
        s.pos   = c.Position();
        s.yaw   = c.Yaw();
        s.speed = glm::length(Flatten(c.Velocity()));
        for (int i = 0; i < 2; ++i) {
            s.foot[i]    = c.BoneWorld(m.foot[i]).pos;
            s.local[i]   = glm::conjugate(YawQuat(s.yaw)) * (s.foot[i] - s.pos);
            s.contact[i] = c.Debug().contact[i];
            s.locked[i]  = c.Debug().locked[i];
        }
        s.hips     = c.BoneWorld(m.hips).pos - s.pos;
        s.resteps  = c.Debug().resteps;
        s.switches = c.Debug().switches;
        auto blend = c.Debug().blend;
        std::sort(blend.begin(), blend.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
        for (size_t i = 0; i < blend.size() && i < 2; ++i) {
            std::string n = blend[i].first;
            if (n.rfind("M_Neutral_", 0) == 0) n = n.substr(10);
            if (n.rfind("M_Relaxed_", 0) == 0) n = "R_" + n.substr(10);
            char buf[96];
            std::snprintf(buf, sizeof buf, "%s%s:%.2f", i ? " " : "", n.c_str(), blend[i].second);
            s.blend += buf;
        }
        out.push_back(s);
        if (exitAt >= 0.0f && t > exitAt + 2.0f) break;
        if (!flat && !started && t > 7.0f) break;
    }
    return out;
}

struct Score {
    float back = 0.0f, backAt = 0.0f, acc = 0.0f, accAt = 0.0f, cross = 10.0f, crossAt = 0.0f, slide = 0.0f;
    int   resteps = 0, switches = 0;
};

Score Judge(const std::vector<Tick>& v, float exitAt) {
    Score s;
    float back[2] = {0.0f, 0.0f};
    int   r0 = -1, w0 = -1;
    for (size_t i = 2; i < v.size(); ++i) {
        const float rel = v[i].t - exitAt;
        if (rel < -0.15f || rel > 1.5f) continue;
        if (r0 < 0) r0 = v[i].resteps, w0 = v[i].switches;
        s.resteps  = v[i].resteps - r0;
        s.switches = v[i].switches - w0;
        const glm::vec3 fwd = DirFromYaw(v[i].yaw);
        for (int f = 0; f < 2; ++f) {
            const glm::vec3 d = v[i].foot[f] - v[i - 1].foot[f];
            // Backwards travel, accumulated while it lasts.
            const float along = glm::dot(d, fwd);
            back[f]           = along < -0.002f ? back[f] - along : 0.0f;
            if (back[f] > s.back) s.back = back[f], s.backAt = rel;
            const float a = glm::length(v[i].foot[f] - 2.0f * v[i - 1].foot[f] + v[i - 2].foot[f]) / (kDt * kDt);
            if (a > s.acc) s.acc = a, s.accAt = rel;
            if (!v[i].trav && v[i].contact[f] > 0.5f && v[i - 1].contact[f] > 0.5f) s.slide += glm::length(Flatten(d));
        }
        const float side = v[i].local[0].x - v[i].local[1].x;
        if (!v[i].trav && side < s.cross) s.cross = side, s.crossAt = rel;
    }
    return s;
}

}  // namespace

int RunExitTrace(int argc, char** argv) {
    std::vector<std::string> lanes;
    std::vector<int>         gaits;
    bool                     trace = false, hold = false, release = false;
    float                    from = -0.4f, to = 1.4f;
    int                      every = 1;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-trace") trace = true;
        else if (a == "-hold") hold = true;
        else if (a == "-release") release = true;
        else if (a == "-from" && i + 1 < argc) from = static_cast<float>(std::atof(argv[++i]));
        else if (a == "-to" && i + 1 < argc) to = static_cast<float>(std::atof(argv[++i]));
        else if (a == "-every" && i + 1 < argc) every = std::max(1, std::atoi(argv[++i]));
        else if (a == "-gait" && i + 1 < argc) {
            const std::string g = argv[++i];
            gaits.push_back(g == "stand" ? 0 : g == "walk" ? 1 : 2);
        } else {
            lanes.push_back(a);
        }
    }
    if (lanes.empty()) lanes = {"flat", "mantle0_75", "mantle1", "mantle1_5", "climb2", "climb2_5", "hurdle0_9", "hurdle1", "angled"};
    if (gaits.empty()) gaits = {0, 1, 2};

    Simulation  sim;
    SimOptions  opt;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::printf("## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    std::puts("lane        gait  stick  move                  | back m (t)    | acc m/s2 (t)  | cross m (t)   | slide | restep switch");
    for (const std::string& lane : lanes) {
        for (int g : gaits) {
            if (lane == "flat" && g == 0) continue;
            for (int h = 0; h < 2; ++h) {
                if ((hold && h == 0) || (release && h == 1)) continue;
                Case        k{lane, g, h == 1};
                float       exitAt = -1.0f;
                std::string slot;
                const auto  v = RunCase(sim, k, exitAt, slot);
                if (exitAt < 0.0f) {
                    std::printf("%-11s %-5s %-6s did not start\n", lane.c_str(), kGaitName[g], k.hold ? "held" : "let go");
                    continue;
                }
                const Score s = Judge(v, exitAt);
                if (slot.rfind("trav_", 0) == 0) slot = slot.substr(5);
                std::printf("%-11s %-5s %-6s %-21s | %5.2f (%+.2f) | %5.0f (%+.2f) | %+5.2f (%+.2f) | %5.2f | %3d %3d\n", lane.c_str(), kGaitName[g], k.hold ? "held" : "let go",
                            slot.c_str(), s.back, s.backAt, s.acc, s.accAt, s.cross, s.crossAt, s.slide, s.resteps, s.switches);
                if (!trace) continue;
                std::puts("    t   state    stick  speed | footL x     y     z  c L | footR x     y     z  c L | hips y | blend");
                int n = 0;
                for (const Tick& q : v) {
                    const float rel = q.t - exitAt;
                    if (rel < from || rel > to || (n++ % every) != 0) continue;
                    std::printf("%+5.2f %-9s %s %5.2f | %+.2f %+.2f %+.2f %.1f %c | %+.2f %+.2f %+.2f %.1f %c | %.2f | %s\n", rel, q.trav ? "trav" : ToString(q.state),
                                q.input ? "fwd" : " - ", q.speed, q.local[0].x, q.local[0].y, q.local[0].z, q.contact[0], q.locked[0] ? 'L' : ' ', q.local[1].x, q.local[1].y,
                                q.local[1].z, q.contact[1], q.locked[1] ? 'L' : ' ', q.hips.y, q.blend.c_str());
                }
            }
        }
    }
    sim.Shutdown();
    return 0;
}
