//   loco_tests body [-joint name] [-stand seconds]
//       the physical body: parts, masses, which pairs collide, and every joint's limits checked
//       against every clip (share of frames outside, the worst one). -joint lists that joint per
//       clip. -stand holds the idle pose with the muscles alone and prints how the body settles.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "TestKit.h"

using namespace kit;

namespace {

const char* ShapeName(const ShapeDesc& s) {
    switch (s.type) {
        case ShapeDesc::Box: return "box";
        case ShapeDesc::Sphere: return "sphere";
        case ShapeDesc::Capsule: return "capsule";
        default: return "other";
    }
}

struct JointStats {
    int         frames = 0, outside = 0;
    float       worst = 0.0f;  // rad past the limit
    std::string worstClip;
    float       worstTime = 0.0f;
    float       angleMin = 1e9f, angleMax = -1e9f, swingMax = 0.0f;
    glm::vec2   swingAt{0.0f};  // direction of the largest swing (parent frame Y, Z)
};

}  // namespace

int RunBodyProbe(int argc, char** argv) {
    std::string jointName;
    float       stand = 0.0f, push = -1.0f, pushDeg = 0.0f, pushTime = 4.0f;
    int         pushPart = Ragdoll::Torso;
    bool        still    = false, verbose = false, localHips = false, feetTrace = false;
    float       feetFrom = 0.0f, feetTo = 0.0f;  // -feet from to: every tick of the feet in that window (s after the shove)
    struct StepCmd {
        int   side = 0;
        float dx = 0.0f, dz = 0.0f, at = 0.0f;
        bool  done = false;
    };
    std::vector<StepCmd> steps;
    std::vector<std::string> sets;  // -t name=value: tuning of the active body
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "-joint" && i + 1 < argc) jointName = argv[++i];
        else if (a == "-stand" && i + 1 < argc) stand = static_cast<float>(std::atof(argv[++i]));
        else if (a == "-push" && i + 1 < argc) push = static_cast<float>(std::atof(argv[++i]));
        else if (a == "-dir" && i + 1 < argc) pushDeg = static_cast<float>(std::atof(argv[++i]));
        else if (a == "-part" && i + 1 < argc) pushPart = std::atoi(argv[++i]);
        else if (a == "-time" && i + 1 < argc) pushTime = static_cast<float>(std::atof(argv[++i]));
        else if (a == "-still") still = true;
        else if (a == "-v") verbose = true;
        else if (a == "-local") localHips = true;
        else if (a == "-step" && i + 4 < argc) {
            // -step side dx dz at: a step of one foot (0 left, 1 right) by (dx, dz) m in character
            // space, `at` s after the shove (use with -still and -t recoverTime=99).
            StepCmd c;
            c.side = std::atoi(argv[++i]);
            c.dx   = static_cast<float>(std::atof(argv[++i]));
            c.dz   = static_cast<float>(std::atof(argv[++i]));
            c.at   = static_cast<float>(std::atof(argv[++i]));
            steps.push_back(c);
        }
        else if (a == "-feet" && i + 2 < argc) {
            feetTrace = true;
            feetFrom  = static_cast<float>(std::atof(argv[++i]));
            feetTo    = static_cast<float>(std::atof(argv[++i]));
        }
        else if (a == "-t" && i + 1 < argc) sets.push_back(argv[++i]);
    }
    Simulation  sim;
    SimOptions  opt;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::fprintf(stderr, "## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    const Skeleton& sk = sim.Skel();
    Character&      pl = sim.Player();
    Ragdoll&        rd = pl.GetRagdoll();
    if (localHips) pl.Body().tuning.stanceHoldsPelvis = false;
    for (const std::string& kv : sets) {
        size_t eq = kv.find('=');
        if (eq == std::string::npos) continue;
        std::string      k = kv.substr(0, eq);
        float            v = static_cast<float>(std::atof(kv.c_str() + eq + 1));
        ActiveBodyTuning& t = pl.Body().tuning;
        const std::pair<const char*, float*> keys[] = {
            {"hip", &t.hip}, {"knee", &t.knee}, {"ankle", &t.ankle}, {"spine", &t.spine}, {"chest", &t.chest}, {"neck", &t.neck},
            {"shoulder", &t.shoulder}, {"elbow", &t.elbow}, {"stanceHz", &t.stanceHz}, {"swingHz", &t.swingHz}, {"trunkHz", &t.trunkHz},
            {"comDamping", &t.comDamping}, {"comGain", &t.comGain}, {"supportMargin", &t.supportMargin}, {"legReach", &t.legReach},
            {"hipsRise", &t.hipsRise}, {"stanceDamping", &t.stanceDamping}, {"doubleDamping", &t.doubleDamping}, {"gravityComp", &t.gravityComp}, {"gravityCompRamp", &t.gravityCompRamp}, {"ankleComp", &t.ankleComp}, {"landReach", &t.landReach}, {"hipsShift", &t.hipsShift}, {"stepAlternate", &t.stepAlternate}, {"settleSpeed", &t.settleSpeed}, {"shiftTime", &t.shiftTime}, {"shiftDone", &t.shiftDone}, {"shiftRate", &t.shiftRate}, {"shiftAbort", &t.shiftAbort}, {"armReact", &t.armReact}, {"armShift", &t.armShift}, {"armReactHz", &t.armReactHz}, {"trunkReact", &t.trunkReact}, {"headLook", &t.headLook}, {"reactAt", &t.reactAt}, {"reactFull", &t.reactFull}, {"holdGain", &t.holdGain}, {"hipsDrop", &t.hipsDrop}, {"footTip", &t.footTip}, {"comVelSmoothing", &t.comVelSmoothing}, {"ankleRoll", &t.ankleRoll}, {"hipTwist", &t.hipTwist}, {"ankleYaw", &t.ankleYaw}, {"supportPelvis", &t.supportPelvis},
            {"supportChest", &t.supportChest}, {"supportHz", &t.supportHz}, {"stepTime", &t.stepTime}, {"stepLift", &t.stepLift},
            {"stepMax", &t.stepMax}, {"stepOvershoot", &t.stepOvershoot}, {"stanceWidth", &t.stanceWidth}, {"fallTilt", &t.fallTilt},
            {"fallHeight", &t.fallHeight}, {"recoverSpeed", &t.recoverSpeed}, {"recoverTilt", &t.recoverTilt}, {"recoverTime", &t.recoverTime},
        };
        float* f = nullptr;
        for (const auto& [name, ptr] : keys)
            if (k == name) f = ptr;
        if (k == "ankleHoldsShin") {
            t.ankleHoldsShin = v != 0.0f;
            continue;
        }
        if (k == "stanceHoldsPelvis") {
            t.stanceHoldsPelvis = v != 0.0f;
            continue;
        }
        if (k == "maxSteps") {
            t.maxSteps = static_cast<int>(v);
            continue;
        }
        if (f) *f = v;
        else std::printf("#B unknown tuning %s\n", k.c_str());
    }
    const auto&     parts = rd.Parts();

    if (push >= 0.0f) {
        // The standing player gets a shove (N s) on one part, from a direction (deg, 0 = from behind,
        // 90 = from the right), and the active body reacts. -still: no shove, the body just stands.
        Run(sim, 1.0f, nullptr);
        const Xform    at  = pl.World();
        const glm::vec3 dir = at.rot * DirFromYaw(Radians(pushDeg));
        glm::vec3       p   = rd.PartPose(pushPart).pos;
        if (still) pl.Push(pushPart, dir * 0.001f, p);
        else pl.Push(pushPart, dir * push, p);
        std::printf("#B push %.0f N s on %s toward %.0f deg (world %+.2f %+.2f)\n", push, RagdollPartName(pushPart), pushDeg, dir.x, dir.z);
        {
            // The stance before the shove, in character space (x left, z forward).
            const Xform inv = at.Inverse();
            glm::vec3   fl = inv.Apply(rd.PartPose(Ragdoll::FootL).pos), fr = inv.Apply(rd.PartPose(Ragdoll::FootR).pos);
            glm::vec3   al = inv.Apply(rd.BoneWorld(Ragdoll::FootL).pos), ar = inv.Apply(rd.BoneWorld(Ragdoll::FootR).pos);
            glm::vec3   c  = inv.Apply(rd.CentreOfMass());
            std::printf("#B stance: foot bodies L %+.3f %+.3f R %+.3f %+.3f (%.3f apart) | ankles L %+.3f %+.3f R %+.3f %+.3f (%.3f apart) | com %+.3f %.3f %+.3f\n",
                        fl.x, fl.z, fr.x, fr.z, glm::length(glm::vec2(fl.x - fr.x, fl.z - fr.z)), al.x, al.z, ar.x, ar.z,
                        glm::length(glm::vec2(al.x - ar.x, al.z - ar.z)), c.x, c.y, c.z);
            // The idle clip itself at its first frame (what the body takes as its standing pose).
            if (const Clip* idle = sim.Anims().Get("idle")) {
                Pose               p;
                std::vector<Xform> g;
                idle->Sample(0.0f, p, sim.Skel());
                ComputeGlobals(sim.Skel(), p, g);
                const auto& m = sim.Skel().Map();
                glm::vec3   il = g[m.foot[kLeft]].pos, ir = g[m.foot[kRight]].pos;
                // Which way the body faces in it: the line across the shoulders and across the hips
                // (0 = square to the character's forward), and the feet's line.
                auto across = [&](int a, int b) {
                    glm::vec3 d = g[a].pos - g[b].pos;
                    return Degrees(std::atan2(-d.z, d.x));
                };
                std::printf("#B idle clip ankles L %+.3f %+.3f R %+.3f %+.3f (%.3f apart) | turned: shoulders %+.0f hips %+.0f feet %+.0f deg | player at %+.2f %+.2f yaw %.0f\n",
                            il.x, il.z, ir.x, ir.z, glm::length(glm::vec2(il.x - ir.x, il.z - ir.z)), across(m.upperArm[kLeft], m.upperArm[kRight]),
                            across(m.thigh[kLeft], m.thigh[kRight]), across(m.foot[kLeft], m.foot[kRight]), at.pos.x, at.pos.z, Degrees(pl.Yaw()));
            }
        }
        const ActiveBody& body = pl.Body();
        int               n    = static_cast<int>(pushTime / kDt);
        float             maxSep = 0.0f, maxOver = 0.0f;
        glm::vec3         start  = rd.CentreOfMass();
        BodyMode lastMode = body.Mode();
        // For the closing "#B result" line (what scripts and the tuning search read).
        float lostAt = -1.0f, maxTilt = 0.0f, minHips = 1e9f, quietSince = -1.0f;
        for (int i = 0; i < n; ++i) {
            for (StepCmd& c : steps) {
                if (c.done || i * kDt < c.at) continue;
                pl.Body().TestStep(c.side, glm::vec3(c.dx, 0.0f, c.dz));
                std::printf("#B step %c by %+.2f %+.2f at %.2f\n", c.side == 0 ? 'L' : 'R', c.dx, c.dz, i * kDt);
                c.done = true;
            }
            sim.Step(PlayerControls{}, kDt);
            {
                const ActiveBodyState& s = body.State();
                const float            t = (i + 1) * kDt;
                if (lostAt < 0.0f && (body.Mode() == BodyMode::Fall || body.Mode() == BodyMode::Airborne || body.Mode() == BodyMode::Limp)) lostAt = t;
                if (lostAt < 0.0f && body.Active()) {
                    maxTilt = std::max(maxTilt, s.tilt);
                    minHips = std::min(minHips, s.hipsHeight);
                }
                // At rest: both feet down, no step under way, the body barely moving.
                bool quiet = lostAt < 0.0f && s.planted[0] && s.planted[1] && s.swingSide < 0 && glm::length(s.comVel) < 0.15f;
                if (!quiet) quietSince = -1.0f;
                else if (quietSince < 0.0f) quietSince = t;
            }
            if (body.Mode() != lastMode) {
                const ActiveBodyState& s = body.State();
                if (body.Mode() == BodyMode::Fall || body.Mode() == BodyMode::Airborne)
                    std::printf("#B lost at %.2f: %s (tilt %.1f hips %.2f steps %d)\n", (i + 1) * kDt, s.lostReason, s.tilt, s.hipsHeight, s.steps);
                lastMode = body.Mode();
            }
            for (int q = 0; q < Ragdoll::PartCount; ++q) {
                if (!rd.Simulated()) break;
                JointState j = rd.Joint(q);
                maxSep       = std::max(maxSep, j.separation);
                maxOver      = std::max(maxOver, j.overLimit);
            }
            if (verbose && rd.Simulated() && body.Active() && (i + 1) % 3 == 0) {
                // Every joint: how far it is from what its muscle aims at (deg), and the aim mode.
                const glm::quat* tg = body.Targets();
                const unsigned char* md = body.Modes();
                std::printf("#B   t %4.2f err", (i + 1) * kDt);
                for (int q : {Ragdoll::ThighL, Ragdoll::ThighR, Ragdoll::CalfL, Ragdoll::CalfR, Ragdoll::FootL, Ragdoll::FootR, Ragdoll::Spine, Ragdoll::Torso}) {
                    const RagdollPart& rp = parts[static_cast<size_t>(q)];
                    glm::quat pa = rd.PartPose(rp.parent).rot, ca = rd.PartPose(q).rot;
                    glm::quat pt = md[q] == DriveKeepChild ? pa : tg[rp.parent];
                    glm::quat ct = md[q] == DriveKeepParent ? ca : tg[q];
                    glm::quat e  = glm::conjugate(glm::conjugate(pa) * ca) * (glm::conjugate(pt) * ct);
                    std::printf(" %s%c %5.1f", rp.name, "LCP"[md[q]], Degrees(2.0f * std::acos(std::min(1.0f, std::abs(e.w)))));
                }
                const ActiveBodyState& s  = body.State();
                glm::vec3              hb = rd.BoneWorld(Ragdoll::Pelvis).pos;
                int   fastest = 0;
                float fastV   = 0.0f;
                for (int q = 0; q < Ragdoll::PartCount; ++q) {
                    float v = glm::length(rd.PartVelocity(q));
                    if (v > fastV) fastV = v, fastest = q;
                }
                std::printf(" | fastest %s %.2f m/s w %.1f | gap %.3f %.3f up %.2f %.2f pl %d%d", RagdollPartName(fastest), fastV,
                            glm::length(rd.PartAngularVelocity(fastest)), s.footGap[0], s.footGap[1], (rd.PartPose(Ragdoll::FootL).rot * kUp).y,
                            (rd.PartPose(Ragdoll::FootR).rot * kUp).y, s.planted[0] ? 1 : 0, s.planted[1] ? 1 : 0);
                if (s.swingSide >= 0) {
                    glm::vec3 fp = rd.PartPose(s.swingSide == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos;
                    std::printf(" | swing %c u %.2f foot %+.2f %.2f %+.2f to %+.2f %.2f %+.2f", s.swingSide == kLeft ? 'L' : 'R', s.swingPhase, fp.x, fp.y, fp.z,
                                s.swingTarget.x, s.swingTarget.y, s.swingTarget.z);
                }
                std::printf(" | cap %+.2f %+.2f com %+.2f %+.2f tilt %.1f facing %+.0f feet yaw %+.0f %+.0f", s.capture.x, s.capture.z, s.com.x, s.com.z, s.tilt,
                            Degrees(body.FacingYaw()), Degrees(YawOfQuat(rd.PartPose(Ragdoll::FootL).rot)), Degrees(YawOfQuat(rd.PartPose(Ragdoll::FootR).rot)));
                std::printf(" | stretch %.3f %.3f knee %.2f %.2f", s.legStretch[0], s.legStretch[1], rd.HingeFlex(Ragdoll::CalfL), rd.HingeFlex(Ragdoll::CalfR));
                std::printf(" | hips %+.3f %.3f %+.3f want %+.3f %.3f %+.3f | com-sup %+.3f %+.3f | pelvis err %.1f\n", hb.x, hb.y, hb.z, s.hipsWant.x, s.hipsWant.y,
                            s.hipsWant.z, s.com.x - s.support.x, s.com.z - s.support.z,
                            Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(rd.PartPose(Ragdoll::Pelvis).rot, tg[Ragdoll::Pelvis]))))));
            }
            if (feetTrace && rd.Simulated() && body.Active() && (i + 1) * kDt >= feetFrom && (i + 1) * kDt <= feetTo) {
                // Every tick: both feet (position, speed, what they touch and how hard) and every
                // contact between two parts of the body (a leg hitting the other).
                std::printf("#B   f %4.2f", (i + 1) * kDt);
                for (int sd = 0; sd < 2; ++sd) {
                    int       f  = sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR;
                    glm::vec3 fp = rd.PartPose(f).pos, fv = rd.PartVelocity(f);
                    float     ground = 0.0f;
                    for (const ContactEvent& c : sim.Physics().Contacts()) {
                        int pa = rd.PartOfBody(c.bodyA), pb = rd.PartOfBody(c.bodyB);
                        if ((pa == f && pb < 0) || (pb == f && pa < 0)) ground += c.impulse;
                    }
                    std::printf(" | %c pos %+.3f %.3f %+.3f v %+.2f %+.2f %+.2f ground %.2f", sd == kLeft ? 'L' : 'R', fp.x, fp.y, fp.z, fv.x, fv.y, fv.z, ground);
                }
                for (const ContactEvent& c : sim.Physics().Contacts()) {
                    int pa = rd.PartOfBody(c.bodyA), pb = rd.PartOfBody(c.bodyB);
                    if (pa >= 0 && pb >= 0) std::printf(" | self %s-%s %.2f", RagdollPartName(pa), RagdollPartName(pb), c.impulse);
                }
                std::printf(" | knee %.2f %.2f\n", rd.HingeFlex(Ragdoll::CalfL), rd.HingeFlex(Ragdoll::CalfR));
            }
            if (i < 12 && rd.Simulated() && !verbose) {
                const ActiveBodyState& s = body.State();
                float                  sole[2], up[2];
                for (int sd = 0; sd < 2; ++sd) {
                    int   f = sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR;
                    Xform fp = rd.PartPose(f);
                    sole[sd] = fp.pos.y - parts[static_cast<size_t>(f)].shape.half.y;
                    up[sd]   = (fp.rot * kUp).y;
                }
                int contacts = 0;
                for (const ContactEvent& c : sim.Physics().Contacts()) contacts += (rd.PartOfBody(c.bodyA) >= 0) != (rd.PartOfBody(c.bodyB) >= 0) ? 1 : 0;
                glm::vec3 hb = rd.BoneWorld(Ragdoll::Pelvis).pos;
                std::printf("#B   tick %2d sole %+.3f %+.3f up %.2f %.2f planted %d%d contacts %d knee flex %.2f %.2f hips %+.3f %.3f %+.3f want %+.3f %.3f %+.3f\n", i,
                            sole[0], sole[1], up[0], up[1], s.planted[0] ? 1 : 0, s.planted[1] ? 1 : 0, contacts, rd.HingeFlex(Ragdoll::CalfL),
                            rd.HingeFlex(Ragdoll::CalfR), hb.x, hb.y, hb.z, s.hipsWant.x, s.hipsWant.y, s.hipsWant.z);
            }
            if ((i + 1) % 6 == 0) {
                const ActiveBodyState& s = body.State();
                glm::vec3              c = rd.Simulated() ? rd.CentreOfMass() : pl.Position();
                std::printf("#B t %4.2f %-10s %-8s com %+.2f %+.2f %+.2f moved %.2f v %.2f cap out %+.2f tilt %4.1f hips %.2f feet %d%d swing %+d steps %d str %.2f | sep %.3f over %.2f\n",
                            (i + 1) * kDt, ToString(pl.State()), ToString(s.mode), c.x, c.y, c.z, glm::length(Flatten(c - start)), glm::length(s.comVel),
                            s.captureOut, s.tilt, s.hipsHeight, s.planted[0] ? 1 : 0, s.planted[1] ? 1 : 0, s.swingSide, s.steps, s.strength, maxSep,
                            maxOver);
                maxSep = maxOver = 0.0f;
            }
        }
        {
            // settled: when the body last came to rest (and stayed so to the end), -1 if it is not
            // at rest at the end.
            const ActiveBodyState& s     = body.State();
            const float            end   = n * kDt;
            const float            settle = quietSince >= 0.0f && end - quietSince >= 0.3f ? quietSince : -1.0f;
            glm::vec3              c     = rd.Simulated() ? rd.CentreOfMass() : pl.Position();
            std::printf("#B result %s lost %.2f steps %d settled %.2f tilt %.1f hips %.3f moved %.2f\n", lostAt < 0.0f ? "kept" : "lost", lostAt, s.steps,
                        settle, maxTilt, minHips > 1e8f ? 0.0f : minHips, glm::length(Flatten(c - start)));
        }
        return 0;
    }
    if (stand > 0.0f) {
        const Clip* idle = sim.Anims().Get("idle");
        if (!idle) return 1;
        Run(sim, 0.5f, nullptr);
        Pose               pose;
        std::vector<Xform> g;
        idle->Sample(0.0f, pose, sk);
        ComputeGlobals(sk, pose, g);
        Xform     at   = pl.World();
        glm::vec3 com0 = rd.CentreOfMass();
        rd.Activate();
        if (std::getenv("LOCO_STAND_ASIS")) {
            // Hold the pose the body is in now (consistent with where both feet are), not the
            // clip's first frame.
            rd.ReadPose(sk, at, pose);
            ComputeGlobals(sk, pose, g);
        }
        Muscle mu;
        mu.hertz     = 6.0f;
        mu.maxTorque = 400.0f;
        std::printf("#B stand: muscles %.0f Hz, %.0f N m, idle pose held, nothing else\n", mu.hertz, mu.maxTorque);
        float     maxSep = 0.0f, maxOver = 0.0f, peak = 0.0f;
        int       peakPart = 0;
        int       n      = static_cast<int>(stand / kDt);
        glm::vec3 foot0[2] = {rd.PartPose(Ragdoll::FootL).pos, rd.PartPose(Ragdoll::FootR).pos};
        for (int i = 0; i < n; ++i) {
            rd.HoldPose(at, g, mu, kDt);
            sim.Step(PlayerControls{}, kDt);
            for (int p = 0; p < Ragdoll::PartCount; ++p) {
                JointState j = rd.Joint(p);
                maxSep       = std::max(maxSep, j.separation);
                maxOver      = std::max(maxOver, j.overLimit);
                float v      = glm::length(rd.PartVelocity(p));
                if (v > peak) peak = v, peakPart = p;
            }
            if ((i + 1) % 30 == 0) {
                glm::vec3 c = rd.CentreOfMass(), v = rd.ComVelocity();
                float     slideL = glm::length(Flatten(rd.PartPose(Ragdoll::FootL).pos - foot0[0]));
                float     slideR = glm::length(Flatten(rd.PartPose(Ragdoll::FootR).pos - foot0[1]));
                std::printf("#B t %5.2f com %+.3f %+.3f %+.3f (moved %.3f) v %.3f pelvis y %.3f head y %.3f | feet slid %.3f %.3f | peak %.2f m/s %s | sep %.4f over %.3f\n",
                            (i + 1) * kDt, c.x, c.y, c.z, glm::length(c - com0), glm::length(v), rd.PartPose(Ragdoll::Pelvis).pos.y,
                            rd.PartPose(Ragdoll::Head).pos.y, slideL, slideR, peak, RagdollPartName(peakPart), maxSep, maxOver);
                if (std::getenv("LOCO_STAND_FEET")) {
                    // How each foot sits: tilt from flat and yaw (deg), speed, push from the ground.
                    std::printf("#B   feet");
                    for (int f : {Ragdoll::FootL, Ragdoll::FootR}) {
                        Xform     fp = rd.PartPose(f);
                        glm::vec3 up = fp.rot * kUp, fv = rd.PartVelocity(f), fw = rd.PartAngularVelocity(f);
                        float     ground = 0.0f;
                        int       points = 0;
                        for (const ContactEvent& ce : sim.Physics().Contacts()) {
                            int pa = rd.PartOfBody(ce.bodyA), pb = rd.PartOfBody(ce.bodyB);
                            if ((pa == f && pb < 0) || (pb == f && pa < 0)) ground += ce.impulse, ++points;
                        }
                        std::printf(" | %s tilt %.2f yaw %+.2f v %+.3f %+.3f %+.3f w %+.2f %+.2f %+.2f ground %.2f (%d)", RagdollPartName(f),
                                    Degrees(std::acos(std::min(1.0f, up.y))), Degrees(YawOfQuat(fp.rot)), fv.x, fv.y, fv.z, fw.x, fw.y, fw.z, ground, points);
                    }
                    std::printf("\n");
                }
                if (std::getenv("LOCO_STAND_JOINTS")) {
                    // How far every joint is from the pose it holds (deg): which one gives way.
                    std::printf("#B   joints");
                    for (int q = 0; q < Ragdoll::PartCount; ++q) {
                        const RagdollPart& rp = parts[static_cast<size_t>(q)];
                        if (rp.parent < 0) continue;
                        glm::quat pa = rd.PartPose(rp.parent).rot, ca = rd.PartPose(q).rot;
                        glm::quat pt = rd.BodyRotFromBone(rp.parent, (at * g[parts[static_cast<size_t>(rp.parent)].bone]).rot);
                        glm::quat ct = rd.BodyRotFromBone(q, (at * g[rp.bone]).rot);
                        glm::quat e  = glm::conjugate(glm::conjugate(pa) * ca) * (glm::conjugate(pt) * ct);
                        std::printf(" %s %.1f", rp.name, Degrees(2.0f * std::acos(std::min(1.0f, std::abs(e.w)))));
                    }
                    for (int q : {Ragdoll::CalfL, Ragdoll::CalfR}) {
                        JointMeasure want = rd.PoseJoint(q, g);
                        JointState   now  = rd.Joint(q);
                        std::printf(" | %s hinge %.3f want %.3f", parts[static_cast<size_t>(q)].name, now.angle, want.angle);
                    }
                    std::printf("\n");
                }
                maxSep = maxOver = peak = 0.0f;
            }
        }
        return 0;
    }

    std::printf("#B %-11s %6s %7s %-8s %s\n", "part", "kg", "parent", "shape", "size (m) | bind centre");
    for (int i = 0; i < Ragdoll::PartCount; ++i) {
        const RagdollPart& p = parts[static_cast<size_t>(i)];
        const ShapeDesc&   s = p.shape;
        char               size[64];
        if (s.type == ShapeDesc::Box) std::snprintf(size, sizeof(size), "%.3f x %.3f x %.3f", s.half.x * 2, s.half.y * 2, s.half.z * 2);
        else if (s.type == ShapeDesc::Capsule) std::snprintf(size, sizeof(size), "r %.3f, length %.3f", s.radius, s.height + 2 * s.radius);
        else std::snprintf(size, sizeof(size), "r %.3f", s.radius);
        std::printf("#B %-11s %6.2f %7s %-8s %s | %.3f %.3f %.3f\n", p.name, p.mass, p.parent >= 0 ? RagdollPartName(p.parent) : "-", ShapeName(s),
                    size, p.bodyBind.pos.x, p.bodyBind.pos.y, p.bodyBind.pos.z);
    }
    std::printf("#B total %.1f kg, %d pairs collide with each other\n", rd.TotalMass(), rd.SelfCollidingPairs());

    // Limits against the animation: every clip at 30 samples a second.
    std::vector<JointStats> st(Ragdoll::PartCount);
    Pose                    pose;
    std::vector<Xform>      g;
    // The axis elbows and knees really fold about in the clips (in the parent's bind frame): the
    // turn from the straight limb to the bent one, averaged over the frames bent more than 0.5 rad.
    {
        const int hingeParts[4] = {Ragdoll::ForeArmL, Ragdoll::ForeArmR, Ragdoll::CalfL, Ragdoll::CalfR};
        for (int hp : hingeParts) {
            const RagdollPart& p = parts[static_cast<size_t>(hp)];
            const RagdollPart& q = parts[static_cast<size_t>(p.parent)];
            glm::vec3          d0 = glm::conjugate(q.bodyBind.rot) * (p.bodyBind.rot * kUp), sum(0.0f);
            int                n  = 0;
            for (const auto& slot : sim.Anims().Slots()) {
                if (!slot.clip) continue;
                for (int f = 0; f <= 20; ++f) {
                    slot.clip->Sample(slot.clip->duration * static_cast<float>(f) / 20.0f, pose, sk);
                    ComputeGlobals(sk, pose, g);
                    glm::quat a = (g[q.bone] * q.boneToBody).rot, b = (g[p.bone] * p.boneToBody).rot;
                    glm::vec3 d = glm::conjugate(a) * (b * kUp);
                    glm::vec3 c = glm::cross(d0, d);
                    if (std::asin(std::min(1.0f, glm::length(c))) < 0.5f && glm::dot(d0, d) > 0.0f) continue;
                    sum += glm::normalize(c);
                    ++n;
                }
            }
            glm::vec3 axis = n > 0 ? q.bodyBind.rot * glm::normalize(sum) : glm::vec3(0.0f);
            glm::vec3 mine = q.bodyBind.rot * p.hingeAxis;
            std::printf("#B fold axis %-10s clips (%+.3f %+.3f %+.3f) from %d frames | joint (%+.3f %+.3f %+.3f) | %.1f deg apart\n", p.name, axis.x,
                        axis.y, axis.z, n, mine.x, mine.y, mine.z, Degrees(std::acos(std::clamp(glm::dot(axis, mine), -1.0f, 1.0f))));
        }
    }
    for (const auto& slot : sim.Anims().Slots()) {
        if (!slot.clip) continue;
        const Clip& c = *slot.clip;
        int         n = std::max(2, static_cast<int>(c.duration * 30.0f));
        std::vector<JointStats> clipSt(Ragdoll::PartCount);
        for (int f = 0; f <= n; ++f) {
            float t = c.duration * static_cast<float>(f) / static_cast<float>(n);
            c.Sample(t, pose, sk);
            ComputeGlobals(sk, pose, g);
            for (int p = 0; p < Ragdoll::PartCount; ++p) {
                if (parts[static_cast<size_t>(p)].parent < 0) continue;
                JointMeasure m    = rd.PoseJoint(p, g);
                float        over = std::max({0.0f, -m.twistDist, parts[static_cast<size_t>(p)].joint.hinge ? 0.0f : -m.swingDist});
                for (JointStats* s : {&st[static_cast<size_t>(p)], &clipSt[static_cast<size_t>(p)]}) {
                    ++s->frames;
                    if (over > 0.02f) ++s->outside;
                    if (over > s->worst) {
                        s->worst     = over;
                        s->worstClip = slot.name;
                        s->worstTime = t;
                    }
                    s->angleMin = std::min(s->angleMin, m.angle);
                    s->angleMax = std::max(s->angleMax, m.angle);
                    if (std::max(m.swing, m.offAxis) > s->swingMax) {
                        s->swingMax = std::max(m.swing, m.offAxis);
                        s->swingAt  = m.swingDir;
                    }
                }
            }
        }
        if (!jointName.empty()) {
            for (int p = 0; p < Ragdoll::PartCount; ++p) {
                if (jointName != parts[static_cast<size_t>(p)].name) continue;
                const JointStats& s = clipSt[static_cast<size_t>(p)];
                std::printf("#B %-22s angle %+.2f..%+.2f swing max %.2f toward (%+.2f %+.2f) | outside %3.0f%% worst %.2f @%.2f\n", slot.name.c_str(),
                            s.angleMin, s.angleMax, s.swingMax, s.swingAt.x, s.swingAt.y, 100.0f * s.outside / std::max(1, s.frames), s.worst,
                            s.worstTime);
            }
        }
    }
    std::printf("#B %-11s %-26s %-16s %-24s %7s %s\n", "joint", "limits", "seen angle", "seen swing max (dir)", "outside", "worst");
    for (int p = 0; p < Ragdoll::PartCount; ++p) {
        const RagdollPart& rp = parts[static_cast<size_t>(p)];
        if (rp.parent < 0) continue;
        const JointStats& s = st[static_cast<size_t>(p)];
        char              lim[64];
        if (rp.joint.hinge) std::snprintf(lim, sizeof(lim), "hinge %+.2f..%+.2f", rp.joint.lo, rp.joint.hi);
        else std::snprintf(lim, sizeof(lim), "cone %.2f/%.2f tw %+.2f..%+.2f", rp.joint.swingY, rp.joint.swingZ, rp.joint.twistLo, rp.joint.twistHi);
        std::printf("#B %-11s %-26s %+.2f..%+.2f     %.2f (%+.2f %+.2f)       %5.1f%% %.2f %s@%.2f\n", rp.name, lim, s.angleMin, s.angleMax, s.swingMax,
                    s.swingAt.x, s.swingAt.y, 100.0f * s.outside / std::max(1, s.frames), s.worst, s.worstClip.c_str(), s.worstTime);
    }
    return 0;
}
