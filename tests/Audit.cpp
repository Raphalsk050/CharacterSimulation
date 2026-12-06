// Animation audits. Both print a short text report meant to be read instead of watching a video.
//
//   loco_tests audit [filter] [-top N] [-ascii N] [-at seconds]... [-npc]
//       runs the scenarios with a MotionAudit attached and lists what looked wrong: by kind,
//       by scenario, and the worst incidents with when / what / in which state and clip.
//       -ascii N draws the pose at the peak of the first N incidents; -at T draws the player
//       at T seconds into each scenario that ran (use with a filter).
//
//   loco_tests clips [filter] [-v] [-pose slot seconds]
//       checks every clip of the animation set on its own: loop seam, pops inside the clip,
//       joints past their limits, body parts inside each other, feet under the floor, bones
//       that never move. Only clips with something to say are listed (-v: all).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#ifdef _WIN32
#include <io.h>
#define LOCO_DUP _dup
#define LOCO_DUP2 _dup2
#define LOCO_NULL "NUL"
#else
#include <unistd.h>
#define LOCO_DUP dup
#define LOCO_DUP2 dup2
#define LOCO_NULL "/dev/null"
#endif

#include "TestKit.h"
#include "anim/PoseAudit.h"
#include "sim/MotionAudit.h"

using namespace kit;

std::vector<kit::Scenario> AllScenarios();

namespace {

// The scenarios print their own checks; an audit run only wants the audit.
struct Mute {
    int saved = -1;
    Mute() {
        std::fflush(stdout);
        saved = LOCO_DUP(1);
        if (!std::freopen(LOCO_NULL, "w", stdout)) saved = -1;
    }
    ~Mute() {
        std::fflush(stdout);
        if (saved >= 0) {
            LOCO_DUP2(saved, 1);
#ifdef _WIN32
            _close(saved);
#else
            close(saved);
#endif
        }
    }
};

bool InitSim(Simulation& sim) {
    SimOptions  opt;
    std::string err;
    Mute        mute;
    if (!sim.Init(opt, &err)) {
        std::fprintf(stderr, "## FAIL simulation init: %s\n", err.c_str());
        return false;
    }
    return true;
}

}  // namespace

int RunAudit(int argc, char** argv) {
    std::string filter;
    int         top = 30, ascii = 0;
    MotionAudit audit;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "-top" && i + 1 < argc) top = std::atoi(argv[++i]);
        else if (a == "-ascii" && i + 1 < argc) ascii = std::atoi(argv[++i]);
        else if (a == "-at" && i + 1 < argc) audit.snapshotTimes.push_back(static_cast<float>(std::atof(argv[++i])));
        else if (a == "-npc") audit.allCharacters = true;
        else filter = a;
    }
    Simulation sim;
    if (!InitSim(sim)) return 1;
    sim.audit = &audit;
    int failed = 0;
    for (const auto& sc : AllScenarios()) {
        if (!filter.empty() && std::string(sc.name).find(filter) == std::string::npos) continue;
        // These measure the machine or the blend tables, not a motion.
        if (std::strcmp(sc.name, "perf") == 0 || std::strcmp(sc.name, "determinism") == 0) continue;
        Report r;
        r.scenario = sc.name;
        {
            Mute mute;
            sim.Reset();
            audit.Begin(sim, sc.name);
            sc.run(sim, r);
            audit.End();
        }
        failed += r.failed;
    }
    sim.audit = nullptr;
    audit.Print(top, ascii);
    if (failed) std::printf("#A note: %d scenario checks failed in this run (see `loco_tests run`)\n", failed);
    return 0;
}

int RunClipAudit(int argc, char** argv) {
    std::string filter, poseSlot;
    float       poseTime = 0.0f;
    bool        verbose  = false, shape = false;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "-v") verbose = true;
        else if (a == "-shape") shape = true;
        else if (a == "-pose" && i + 2 < argc) {
            poseSlot = argv[++i];
            poseTime = static_cast<float>(std::atof(argv[++i]));
        } else if (a == "-track" && i + 1 < argc) {
            poseSlot = argv[++i];
            poseTime = -1.0f;  // the whole clip: hips and feet heights over time
        } else if (a == "-bones" && i + 1 < argc) {
            poseSlot = argv[++i];
            poseTime = -2.0f;  // where the body faces and stands, at the start, middle and end
        } else filter = a;
    }
    Simulation sim;
    if (!InitSim(sim)) return 1;
    const Skeleton& sk = sim.Skel();
    BodyModel       body;
    body.Build(sk);
    Pose               pose;
    std::vector<Xform> g;
    if (const Clip* idle = sim.Anims().Get("idle")) {
        for (int i = 0; i < 8; ++i) {
            idle->Sample(idle->duration * static_cast<float>(i) / 8.0f, pose, sk);
            ComputeGlobals(sk, pose, g);
            body.Calibrate(sk, g);
        }
    }
    if (!poseSlot.empty()) {
        const Clip* clip = sim.Anims().Get(poseSlot);
        if (!clip) {
            std::printf("#C no clip in slot '%s'\n", poseSlot.c_str());
            return 1;
        }
        if (poseTime < -1.5f) {
            // The way each part faces (its bind-pose forward, turned as the clip has it: degrees from
            // the root's +Z towards +X, the root's left), and where the parts are on the root (x to
            // the left, z ahead), at the clip's start, middle and end.
            const auto& m = sk.Map();
            std::printf("#C bones %s (%s) %.2f s | t, facing pelvis chest head (deg), on root x z: pelvis head handR handL footR footL, root motion x z yaw\n", poseSlot.c_str(), clip->name.c_str(), clip->duration);
            for (float f : {0.0f, 0.5f, 1.0f}) {
                const float t = clip->duration * f;
                clip->Sample(t, pose, sk);
                ComputeGlobals(sk, pose, g);
                auto faces = [&](int b) {
                    const glm::vec3 d = g[b].rot * (glm::conjugate(sk[b].bindGlobal.rot) * kFwd);
                    return Degrees(std::atan2(d.x, d.z));
                };
                const Xform rm = clip->RootDelta(0.0f, t);
                auto        at = [&](int b) { return glm::vec2(g[b].pos.x, g[b].pos.z); };
                const glm::vec2 p = at(m.hips), h = at(m.head), hr = at(m.hand[kRight]), hl = at(m.hand[kLeft]), fr = at(m.foot[kRight]), fl = at(m.foot[kLeft]);
                std::printf("#C %5.2f  face %5.0f %5.0f %5.0f  pelvis %5.2f %5.2f  head %5.2f %5.2f y %4.2f  hR %5.2f %5.2f  hL %5.2f %5.2f  fR %5.2f %5.2f  fL %5.2f %5.2f  root %5.2f %5.2f %4.0f\n", t, faces(m.hips),
                            faces(m.chest), faces(m.head), p.x, p.y, h.x, h.y, g[m.head].pos.y, hr.x, hr.y, hl.x, hl.y, fr.x, fr.y, fl.x, fl.y, rm.pos.x, rm.pos.z, Degrees(YawOfQuat(rm.rot)));
            }
            return 0;
        }
        if (poseTime < 0.0f) {
            const auto& m = sk.Map();
            std::printf("#C track %s (%s) %.2f s, standing hips %.3f | t, hips y, feet y L R, root motion x z\n", poseSlot.c_str(), clip->name.c_str(),
                        clip->duration, sk.HipHeight());
            for (int i = 0; i <= 16; ++i) {
                float t = clip->duration * static_cast<float>(i) / 16.0f;
                clip->Sample(t, pose, sk);
                ComputeGlobals(sk, pose, g);
                Xform rm = clip->RootDelta(0.0f, t);
                // The hips on the clip's root (where they sit off the capsule) and the way the chest
                // faces, the shoulders' line turned to forward (+Z), degrees towards +X.
                const glm::vec3 lr    = g[m.clavicle[kLeft]].pos - g[m.clavicle[kRight]].pos;
                const float     chest = Degrees(std::atan2(-lr.z, lr.x));
                // The hands on the clip's root (x to the left, y up, z ahead): an aim holds the right
                // one out ahead at the shoulder; a clip turned the wrong way has it behind.
                const glm::vec3 hr = g[m.hand[kRight]].pos, hl = g[m.hand[kLeft]].pos;
                std::printf("#C %5.2f  hips %6.3f  feet %6.3f %6.3f  root %6.3f %6.3f  on root %6.3f %6.3f  chest %5.0f  hand R %5.2f %5.2f %5.2f  L %5.2f %5.2f %5.2f\n", t,
                            g[m.hips].pos.y, g[m.foot[0]].pos.y, g[m.foot[1]].pos.y, rm.pos.x, rm.pos.z, g[m.hips].pos.x, g[m.hips].pos.z, chest, hr.x, hr.y, hr.z, hl.x, hl.y, hl.z);
            }
            return 0;
        }
        clip->Sample(poseTime, pose, sk);
        ComputeGlobals(sk, pose, g);
        std::printf("#C pose %s (%s) t=%.2f of %.2f\n%s", poseSlot.c_str(), clip->name.c_str(), poseTime, clip->duration, AsciiPose(sk, g).c_str());
        return 0;
    }
    int listed = 0, total = 0;
    std::printf("#C %-22s %5s %4s %5s | %s\n", "slot", "dur", "loop", "m/s", "findings (value, limit in brackets)");
    for (const auto& slot : sim.Anims().Slots()) {
        if (!filter.empty() && slot.name.find(filter) == std::string::npos) continue;
        ++total;
        if (!slot.clip) {
            std::printf("#C %-22s FAILED TO IMPORT: %s\n", slot.name.c_str(), slot.error.c_str());
            ++listed;
            continue;
        }
        const Clip& c = *slot.clip;
        ClipAudit   a = AuditClip(sk, body, c);
        std::string notes;
        char        buf[200];
        if (c.loop && a.seamDeg > 3.0f && a.seamRatio > 4.0f) {
            std::snprintf(buf, sizeof(buf), "seam %.1fdeg = %.0fx a normal step; ", a.seamDeg, a.seamRatio);
            notes += buf;
        }
        if (a.popMax > LimitOf(FaultKind::Pop)) {
            std::snprintf(buf, sizeof(buf), "pop %.0f rad/s2 [%.0f] %s @%.2f; ", a.popMax, LimitOf(FaultKind::Pop), a.popBone.c_str(), a.popTime);
            notes += buf;
        }
        if (a.jointWorstRatio > 0.0f) {
            std::snprintf(buf, sizeof(buf), "%s %.0f [%.0f] %s @%.2f, %.0f%% of clip; ", ToString(a.jointWorst), a.jointMax[static_cast<int>(a.jointWorst)],
                          LimitOf(a.jointWorst), a.jointBone.c_str(), a.jointTime, a.jointShare * 100.0f);
            notes += buf;
        }
        if (a.selfMax > 0.0f) {
            std::snprintf(buf, sizeof(buf), "self_hit %.2fm [%.2f] %s, %.0f%% of clip; ", a.selfMax, LimitOf(FaultKind::SelfHit), a.selfPair.c_str(), a.selfShare * 100.0f);
            notes += buf;
        }
        if (a.sinkMax > 0.05f && c.strideTime > 0.0f) {
            std::snprintf(buf, sizeof(buf), "foot %.2fm under the floor; ", a.sinkMax);
            notes += buf;
        }
        if (a.still > 0.3f) {
            std::snprintf(buf, sizeof(buf), "%.0f%% of the major bones never move; ", a.still * 100.0f);
            notes += buf;
        }
        if (c.strideTime > 0.0f && c.maxFootSlide > 0.25f) {
            std::snprintf(buf, sizeof(buf), "planted foot drifts %.2f m/s; ", c.maxFootSlide);
            notes += buf;
        }
        if (slot.report.matchedBones < sk.Count() * 3 / 4) {
            std::snprintf(buf, sizeof(buf), "only %d/%d bones matched; ", slot.report.matchedBones, sk.Count());
            notes += buf;
        }
        if (shape) {
            // How the body stands over the clip, for sets read wholesale: the trunk's lean from
            // upright at the first frame (a clip on the wrong up axis lies at 90), the lowest bone
            // over the clip (under the floor) and at its highest (floating), the hips at the start.
            const auto& m    = sk.Map();
            float       tilt = 0.0f, lowMin = 1e9f, lowMax = -1e9f, hips0 = 0.0f;
            for (int i = 0; i <= 16; ++i) {
                c.Sample(c.duration * static_cast<float>(i) / 16.0f, pose, sk);
                ComputeGlobals(sk, pose, g);
                float low = 1e9f;
                for (int b = 0; b < sk.Count(); ++b)
                    if (sk[b].name.rfind("ik_", 0) != 0 && sk[b].name.rfind("weapon_", 0) != 0 && sk[b].name != "attach" && sk[b].parent >= 0)
                        low = std::min(low, g[b].pos.y);
                lowMin = std::min(lowMin, low);
                lowMax = std::max(lowMax, low);
                if (i == 0) {
                    const glm::vec3 up = glm::normalize(g[m.head].pos - g[m.hips].pos);
                    tilt               = Degrees(std::acos(std::clamp(up.y, -1.0f, 1.0f)));
                    hips0              = g[m.hips].pos.y;
                }
            }
            if (slot.report.turnedAbout) notes += "turned about; ";
            if (slot.report.loopSnapped) notes += "last frame snapped back; ";
            if (slot.report.rootPulled > 0.0f) {
                std::snprintf(buf, sizeof(buf), "root drawn %.3f to the hips; ", slot.report.rootPulled);
                notes += buf;
            }
            if (slot.report.lifted > 0.0f) {
                std::snprintf(buf, sizeof(buf), "lifted %.3f (%s); ", slot.report.lifted, slot.report.liftedBone.c_str());
                notes += buf;
            }
            std::printf("#S %s|%.2f|%.2f|%.0f|%.3f|%.3f|%.3f|%d|%s\n", slot.name.c_str(), c.duration, c.speed, tilt, lowMin, lowMax, hips0, slot.report.matchedBones,
                        notes.c_str());
            continue;
        }
        if (notes.empty() && !verbose) continue;
        ++listed;
        std::printf("#C %-22s %5.2f %4d %5.2f | %s\n", slot.name.c_str(), c.duration, c.loop ? 1 : 0, c.speed, notes.empty() ? "clean" : notes.c_str());
    }
    std::printf("#C ==== %d clips, %d with findings\n", total, verbose ? -1 : listed);
    return 0;
}
