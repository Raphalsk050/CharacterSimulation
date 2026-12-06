//   loco_tests traverse <clip file or folder | trav_ slot prefix of the loaded set> [-every s] [-height m]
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
#include <memory>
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
        std::puts("usage: loco_tests traverse <clip file or folder | trav_ slot prefix of the loaded set> [-every s] [-height m]");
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
    // Slots of the loaded set (LOCO_ANIMSET) as the game has them, or files read afresh.
    struct Item {
        std::string           name;
        const Clip*           clip = nullptr;
        std::shared_ptr<Clip> own;
        float                 height = 0.0f;
    };
    std::vector<Item> items;
    const std::string arg = argv[2];
    if (arg.rfind("trav_", 0) == 0) {
        for (const AnimSlot& as : sim.Anims().Slots()) {
            if (as.name.rfind(arg, 0) != 0) continue;
            Item it;
            it.name   = as.name;
            it.clip   = sim.Anims().Get(as.name);
            it.height = as.obstacle > 0.0f ? as.obstacle : (as.name.find("climb") != std::string::npos ? 2.5f : 1.0f);
            if (it.clip) items.push_back(it);
        }
    } else {
        std::vector<std::string> files;
        if (std::filesystem::is_directory(arg)) {
            for (auto& e : std::filesystem::directory_iterator(arg)) files.push_back(e.path().string());
            std::sort(files.begin(), files.end());
        } else {
            files.push_back(arg);
        }
        for (const std::string& path : files) {
            ClipImportSettings set;
            set.loop = false;
            ClipImportReport rep;
            Item             it;
            it.name = std::filesystem::path(path).stem().string();
            it.own  = ImportClip(path, sk, set, &rep);
            if (!it.own) {
                std::printf("#T %s FAIL %s\n", it.name.c_str(), rep.error.c_str());
                continue;
            }
            it.clip   = it.own.get();
            it.height = HeightFromName(it.name);
            items.push_back(it);
        }
    }
    for (const Item& it : items) {
        const std::string& name = it.name;
        const Clip&        c    = *it.clip;
        const float        H    = heightArg > 0.0f ? heightArg : it.height;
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
        std::string low = name;
        for (char& ch : low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        TraverseKind kind = low.find("hurdle") != std::string::npos || low.find("vault") != std::string::npos ? TraverseKind::Hurdle
                            : low.find("mantle") != std::string::npos                                           ? TraverseKind::Mantle
                            : low.find("climb") != std::string::npos                                            ? TraverseKind::Climb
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
        // The fastest the head goes up or down (a pop at a seam shows here; the matrix allows 6 m/s).
        {
            float most = 0.0f, at = 0.0f;
            for (int f = 1; f < c.frames; ++f) {
                float v = std::abs(P(f, m.head).y - P(f - 1, m.head).y) / std::max(T(f) - T(f - 1), 1e-4f);
                if (v > most) most = v, at = T(f);
            }
            std::printf("#T   head vertical speed max %.2f m/s at %.2f s\n", most, at);
        }
        if (every <= 0.0f) continue;
        // The motion every `every` seconds.
        std::printf("#T      t  rootZ  hipsY hipsZ | handL y   z | handR y   z | soleL y   z | soleR y   z | head y | furthest bone under the top\n");
        float next = 0.0f;
        for (int f = 0; f < c.frames; ++f) {
            if (T(f) + 1e-4f < next && f != c.frames - 1) continue;
            next += every;
            RootSample rs = c.RootAt(T(f));
            glm::vec3  hl = P(f, m.hand[0]), hr = P(f, m.hand[1]), fl = P(f, m.foot[0]), fr = P(f, m.foot[1]);
            // What decides the face: the bone furthest ahead while below the top.
            int under = -1;
            for (int b = 0; b < sk.Count(); ++b) {
                if (P(f, b).y < H - 0.06f && (under < 0 || P(f, b).z > P(f, under).z)) under = b;
            }
            std::printf("#T   %5.2f %6.2f %6.2f %5.2f | %6.2f %5.2f | %6.2f %5.2f | %6.2f %5.2f | %6.2f %5.2f | %5.2f | %s %.2f %.2f\n", T(f), rs.pos.z, P(f, m.hips).y, P(f, m.hips).z, hl.y, hl.z,
                        hr.y, hr.z, fl.y - ankle[0], fl.z, fr.y - ankle[1], fr.z, P(f, m.head).y, under >= 0 ? sk[under].name.c_str() : "-", under >= 0 ? P(f, under).y : 0.0f,
                        under >= 0 ? P(f, under).z : 0.0f);
        }
    }
    return 0;
}
