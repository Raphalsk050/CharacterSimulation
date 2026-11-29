//   loco_tests loops [seconds] [fingers]
//       Does a looping animation hitch where it wraps? The player stands, walks, jogs and sprints
//       for a while; every tick the turn of every bone is taken (character space), and the ticks
//       where a bone's turning speed changes most are listed with the clip, its phase and the bone.
//       A hitch at the seam shows as the same bone at the same phase once per cycle.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "TestKit.h"

using namespace kit;

int RunLoopCheck(int argc, char** argv) {
    const float seconds = argc > 2 ? static_cast<float>(std::atof(argv[2])) : 12.0f;
    const bool  fingers = argc > 3 && std::strcmp(argv[3], "fingers") == 0;  // the fingers alone (else: every bone but them)
    Simulation  sim;
    SimOptions  opt;
    opt.flatLevel = true;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::fprintf(stderr, "## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    const Skeleton& sk = sim.Skel();
    struct Mode {
        const char* name;
        float       forward;
        bool        walk, sprint;
    };
    const Mode modes[] = {{"stand", 0.0f, false, false}, {"walk", 1.0f, true, false}, {"jog", 1.0f, false, false}, {"sprint", 1.0f, false, true}};
    for (const Mode& md : modes) {
        sim.Reset();
        Character& p = sim.Player();
        auto script = [&](float) {
            PlayerControls c;
            c.move   = {0.0f, md.forward};
            c.walk   = md.walk;
            c.sprint = md.sprint;
            return c;
        };
        Run(sim, 2.5f, script);
        struct Tick {
            float       t, phase, jump, speed, rootStep;
            int         bone;
            std::string clip;
        };
        std::vector<Tick>      ticks;
        std::vector<Xform>     prev = p.Globals();
        std::vector<glm::vec3> prevW(prev.size(), glm::vec3(0.0f));
        glm::vec3              prevPos = p.Position();
        float                  t = 0.0f;
        bool                   first = true;
        auto each = [&](float) {
            t += kDt;
            const auto& g = p.Globals();
            Tick        k{t, p.Debug().phase, 0.0f, 0.0f, glm::length(Flatten(p.Position() - prevPos)) / kDt, -1, p.Debug().clipName};
            for (size_t b = 0; b < g.size() && b < prev.size(); ++b) {
                glm::vec3 w = QuatToScaledAxis(g[b].rot * glm::conjugate(prev[b].rot)) / kDt;
                float     j = glm::length(w - prevW[b]);
                k.speed     = std::max(k.speed, glm::length(w));
                const std::string& bn = sk[static_cast<int>(b)].name;
                const bool finger = bn.find("index") != std::string::npos || bn.find("middle") != std::string::npos || bn.find("ring") != std::string::npos ||
                                    bn.find("pinky") != std::string::npos || bn.find("thumb") != std::string::npos;
                if (fingers != finger) continue;
                if (!first && j > k.jump) k.jump = j, k.bone = static_cast<int>(b);
                prevW[b] = w;
            }
            prev    = g;
            prevPos = p.Position();
            if (!first) ticks.push_back(k);
            first = false;
        };
        Run(sim, seconds, script, nullptr, each);
        std::vector<float> jumps, steps;
        for (const Tick& k : ticks) jumps.push_back(k.jump), steps.push_back(k.rootStep);
        std::sort(jumps.begin(), jumps.end());
        std::sort(steps.begin(), steps.end());
        const float med = jumps[jumps.size() / 2], medStep = steps[steps.size() / 2];
        std::printf("#L %-6s clip %s: median change of bone speed %.2f rad/s per tick, ground speed median %.2f m/s (min %.2f max %.2f)\n", md.name,
                    ticks.back().clip.c_str(), med, medStep, steps.front(), steps.back());
        std::vector<Tick> top = ticks;
        std::sort(top.begin(), top.end(), [](const Tick& a, const Tick& b) { return a.jump > b.jump; });
        for (size_t i = 0; i < top.size() && i < 6; ++i) {
            const Tick& k = top[i];
            std::printf("#L    t %5.2f phase %.3f  %-22s jumps %.1f rad/s in a tick (%.0fx the median), ground %.2f m/s\n", k.t, k.phase,
                        k.bone >= 0 ? sk[k.bone].name.c_str() : "?", k.jump, k.jump / std::max(med, 1e-3f), k.rootStep);
        }
    }
    return 0;
}
