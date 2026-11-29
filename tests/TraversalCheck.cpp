//   loco_tests traverse <clip file or folder> [-every s] [-height m]
//       What a climbing or vaulting clip does, in numbers: where the hands plant and for how long,
//       when each foot leaves the ground and where it comes down, how high the hips go, and the
//       shape of the obstacle the actor must have been climbing (the z range no part of the body
//       below the obstacle's top ever entered). All in the clip's own space at its first frame:
//       metres, +Z ahead, +Y up, the feet on the ground at y = 0.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "TestKit.h"
#include "anim/ClipImporter.h"
#include "anim/Traversal.h"

using namespace kit;

namespace {

// Height of the obstacle written in Epic's clip names: "..._1_0_..." is 1.0 m, "..._2_5_..." 2.5 m.
float HeightFromName(const std::string& name) {
    for (size_t i = 0; i + 2 < name.size(); ++i) {
        if (std::isdigit(static_cast<unsigned char>(name[i])) && name[i + 1] == '_' && std::isdigit(static_cast<unsigned char>(name[i + 2])) &&
            (i == 0 || name[i - 1] == '_') && (i + 3 >= name.size() || name[i + 3] == '_'))
            return static_cast<float>(name[i] - '0') + 0.1f * static_cast<float>(name[i + 2] - '0');
    }
    return 0.0f;
}

}  // namespace

int RunTraversalCheck(int argc, char** argv) {
    if (argc < 3) {
        std::puts("usage: loco_tests traverse <clip file or folder> [-every s] [-height m]");
        return 1;
    }
    float every = 0.0f, heightArg = 0.0f;
    for (int i = 3; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "-every") == 0) every = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-height") == 0) heightArg = static_cast<float>(std::atof(argv[++i]));
    }
    Simulation sim;
    SimOptions opt;
    opt.flatLevel = true;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::fprintf(stderr, "## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    const Skeleton&    sk = sim.Skel();
    const HumanoidMap& m  = sk.Map();
    std::vector<std::string> files;
    if (std::filesystem::is_directory(argv[2])) {
        for (auto& e : std::filesystem::directory_iterator(argv[2])) files.push_back(e.path().string());
        std::sort(files.begin(), files.end());
    } else {
        files.push_back(argv[2]);
    }
    for (const std::string& path : files) {
        ClipImportSettings set;
        set.loop = false;
        ClipImportReport rep;
        auto             clip = ImportClip(path, sk, set, &rep);
        const std::string name = std::filesystem::path(path).stem().string();
        if (!clip) {
            std::printf("#T %s FAIL %s\n", name.c_str(), rep.error.c_str());
            continue;
        }
        const Clip& c = *clip;
        const float H = heightArg > 0.0f ? heightArg : HeightFromName(name);
        // Every frame in clip space.
        std::vector<std::vector<Xform>> G(static_cast<size_t>(c.frames));
        Pose                            pose;
        for (int f = 0; f < c.frames; ++f) {
            float t = c.duration * static_cast<float>(f) / static_cast<float>(c.frames - 1);
            c.Sample(t, pose, sk);
            std::vector<Xform> g;
            ComputeGlobals(sk, pose, g);
            RootSample rs = c.RootAt(t);
            Xform      root{rs.pos, YawQuat(rs.yaw)};
            for (auto& x : g) x = root * x;
            G[static_cast<size_t>(f)] = g;
        }
        auto P   = [&](int f, int b) { return G[static_cast<size_t>(f)][static_cast<size_t>(b)].pos; };
        auto T   = [&](int f) { return c.duration * static_cast<float>(f) / static_cast<float>(c.frames - 1); };
        auto vel = [&](int f, int b) {
            int a = std::max(0, f - 1), z = std::min(c.frames - 1, f + 1);
            return (P(z, b) - P(a, b)) / std::max(T(z) - T(a), 1e-4f);
        };
        const float ankle[2] = {sk.AnkleHeight(kLeft), sk.AnkleHeight(kRight)};
        RootSample  end      = c.motion.back();
        float       hipsTop = -1e9f, hipsTopT = 0.0f;
        for (int f = 0; f < c.frames; ++f) {
            if (P(f, m.hips).y > hipsTop) hipsTop = P(f, m.hips).y, hipsTopT = T(f);
        }
        std::printf("#T ==== %s: %.2f s, obstacle %.2f m (name), root ends (%.2f, %.2f) turned %.0f deg, hips %.2f -> top %.2f at %.2f s -> %.2f\n", name.c_str(), c.duration, H,
                    end.pos.x, end.pos.z, Degrees(end.yaw), P(0, m.hips).y, hipsTop, hipsTopT, P(c.frames - 1, m.hips).y);
        // What the character reads off it to play it against a real obstacle.
        TraverseKind kind = name.find("Hurdle") != std::string::npos || name.find("Vault") != std::string::npos ? TraverseKind::Hurdle
                            : name.find("Climb") != std::string::npos                                             ? TraverseKind::Climb
                                                                                                                   : TraverseKind::Mantle;
        if (H > 0.0f) {
            TraverseClip a = AnalyzeTraverse(c, sk, kind, H);
            if (!a.ok) {
                std::printf("#T   %s: NOT USABLE: %s\n", ToString(kind), a.problem.c_str());
            } else {
                std::printf("#T   %s: face z %.2f back z %.2f, feet off %.2f / %.2f s, %s %.2f s, apex %.2f s, rise by %.2f s, aligned by %.2f s, exit %.2f s\n",
                            ToString(kind), a.face, a.back, a.firstOff, a.lastOff, kind == TraverseKind::Hurdle ? "down behind" : "on top", a.land, a.apex, a.rise,
                            a.align, a.exit);
                std::printf("#T   speed %.2f m/s at the start, %.2f at the exit; face %.2f m ahead at the start, %.2f at the take-off\n", a.startSpeed, a.exitSpeed,
                            a.FaceDistance(c, 0.0f), a.FaceDistance(c, a.lastOff));
                for (int s = 0; s < 2; ++s) {
                    if (a.hand[s].t0 < 0.0f) std::printf("#T   hand_%c: never rests on the top\n", s ? 'r' : 'l');
                    else
                        std::printf("#T   hand_%c: rests %.2f..%.2f s, wrist (%.2f %.2f %.2f) = %.2f above the top, %.2f past the face\n", s ? 'r' : 'l', a.hand[s].t0,
                                    a.hand[s].t1, a.hand[s].wrist.x, a.hand[s].wrist.y, a.hand[s].wrist.z, a.hand[s].wrist.y - H, a.hand[s].wrist.z - a.face);
                }
            }
        }
        if (every <= 0.0f) continue;
        // The motion every `every` seconds.
        std::printf("#T      t  rootZ  hipsY hipsZ | handL y   z | handR y   z | soleL y   z | soleR y   z | head y\n");
        float next = 0.0f;
        for (int f = 0; f < c.frames; ++f) {
            if (T(f) + 1e-4f < next && f != c.frames - 1) continue;
            next += every;
            RootSample rs = c.RootAt(T(f));
            glm::vec3  hl = P(f, m.hand[0]), hr = P(f, m.hand[1]), fl = P(f, m.foot[0]), fr = P(f, m.foot[1]);
            std::printf("#T   %5.2f %6.2f %6.2f %5.2f | %6.2f %5.2f | %6.2f %5.2f | %6.2f %5.2f | %6.2f %5.2f | %5.2f\n", T(f), rs.pos.z, P(f, m.hips).y, P(f, m.hips).z, hl.y, hl.z, hr.y, hr.z,
                        fl.y - ankle[0], fl.z, fr.y - ankle[1], fr.z, P(f, m.head).y);
        }
    }
    return 0;
}
