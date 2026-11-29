#pragma once
// BodyTrace - records everything the physical body does, every tick, to a file that
// scripts/bodylab.py reads: where every bone is and how it is turned, how fast every part moves,
// what every muscle aimed for and how hard it pulled, what the limits pushed back with, and what
// the controller was thinking (mode, capture point, step, reaction). It is the "video" of a test,
// in numbers: nothing is judged here.
//
// File: one line of JSON (the layout), then rows of little-endian float32.
// Positions and rotations are in the space of the character as it stood when the trace began
// (origin at its feet, +x left, +y up, +z forward), so "forward" means the same in every case.
#include <cstdio>
#include <string>
#include <vector>

#include "sim/Simulation.h"

namespace kit {

using namespace loco;

class BodyTrace {
   public:
    // meta: extra JSON members for the header, e.g. "\"case\":\"chest_040\",\"dir\":[0,0,1]".
    void Begin(Simulation& sim, const std::string& path, const std::string& meta) {
        path_ = path, meta_ = meta, rows_.clear(), n_ = 0, zero_ = 0.0f, time_ = 0.0f, prop_ = -1;
        const Character& p = sim.Player();
        origin_ = p.Position();
        yaw0_   = p.Yaw();
        toChar_ = glm::conjugate(YawQuat(yaw0_));
        on_     = true;
    }
    bool On() const { return on_; }
    void SetProp(int prop) { prop_ = prop; }
    // The blow lands now: times are counted from here.
    void MarkZero() { zero_ = time_; }

    void Sample(Simulation& sim, float dt) {
        if (!on_) return;
        time_ += dt;
        const Character&       p    = sim.Player();
        const Ragdoll&         rd   = p.GetRagdoll();
        const ActiveBody&      body = p.Body();
        const ActiveBodyState& s    = body.State();
        const bool             act  = body.Active();
        auto P = [&](const glm::vec3& w) { return toChar_ * (w - origin_); };
        auto V = [&](const glm::vec3& w) { return toChar_ * w; };
        auto put  = [&](float v) { rows_.push_back(v); };
        auto put3 = [&](const glm::vec3& v) { rows_.push_back(v.x), rows_.push_back(v.y), rows_.push_back(v.z); };
        const size_t start = rows_.size();
        // ---- the whole body and the controller (kGlobals) ----
        put(time_);
        put(static_cast<float>(static_cast<int>(p.State())));
        put(act ? static_cast<float>(static_cast<int>(s.mode)) : 0.0f);
        put(act ? s.modeTime : 0.0f);
        put(p.Health());
        put3(P(p.Position()));
        put(Degrees(AngleDiff(p.Yaw(), yaw0_)));
        put3(P(rd.CentreOfMass()));
        put3(V(rd.ComVelocity()));
        const glm::vec3 cp = act ? P(s.capture) : glm::vec3(0.0f), sup = act ? P(s.support) : glm::vec3(0.0f);
        put(cp.x), put(cp.z), put(act ? std::min(s.captureOut, 9.0f) : 0.0f), put(sup.x), put(sup.z);
        put(act ? s.tilt : 0.0f), put(act ? s.hipsHeight : 0.0f);
        put(act && s.planted[0] ? 1.0f : 0.0f), put(act && s.planted[1] ? 1.0f : 0.0f), put(act ? s.footGap[0] : 0.0f), put(act ? s.footGap[1] : 0.0f);
        put(act ? static_cast<float>(s.swingSide) : -1.0f), put(act ? s.swingPhase : 0.0f), put(act ? static_cast<float>(s.steps) : 0.0f);
        const glm::vec3 rdir = act ? body.ReactionDir() : glm::vec3(0.0f);
        put(act ? s.react : 0.0f), put(rdir.x), put(rdir.z), put(act ? s.assist : 0.0f), put(act ? s.strength : 0.0f);
        put(act ? s.crouch : 0.0f), put(act ? s.flinch : 0.0f), put(act ? s.guard : 0.0f), put(act ? s.give.x : 0.0f), put(act ? s.give.z : 0.0f);
        put(act && s.shifting ? 1.0f : 0.0f);
        put(act ? rd.SupportTorque(0) : 0.0f), put(act ? rd.SupportTorque(1) : 0.0f);
        const bool hasProp = prop_ >= 0 && prop_ < static_cast<int>(sim.Props().size()) && sim.Props()[static_cast<size_t>(prop_)].body >= 0;
        put(hasProp ? 1.0f : 0.0f);
        if (hasProp) {
            int b = sim.Props()[static_cast<size_t>(prop_)].body;
            put3(P(rd.World()->GetPose(b).pos)), put3(V(rd.World()->LinearVelocity(b)));
        } else {
            put3(glm::vec3(0.0f)), put3(glm::vec3(0.0f));
        }
        put(p.Metrics().poseSpeed);
        put(act && s.handReach[0] ? 1.0f : 0.0f), put(act && s.handReach[1] ? 1.0f : 0.0f);
        put(act && s.matching ? 1.0f : 0.0f);
        if (n_ == 0) globals_ = static_cast<int>(rows_.size() - start);
        // ---- every part (kPartCols each) ----
        const bool sim240 = rd.Simulated();
        for (int i = 0; i < Ragdoll::PartCount; ++i) {
            const RagdollPart& part = rd.Parts()[static_cast<size_t>(i)];
            const Xform        bone = rd.BoneWorld(i), pose = rd.PartPose(i);
            const glm::quat    q    = QuatAbs(glm::normalize(toChar_ * bone.rot));
            put3(P(bone.pos));
            put(q.w), put(q.x), put(q.y), put(q.z);
            put3(P(pose.pos));
            put3(V(rd.PartVelocity(i)));
            put3(V(rd.PartAngularVelocity(i)));
            put(act && s.touching[i] ? 1.0f : 0.0f);
            if (part.constraint >= 0 && sim240) {
                const JointState js  = rd.Joint(i);
                const Muscle&    mu  = body.Muscles()[i];
                put3(QuatToScaledAxis(js.relative));
                put3(act && part.hasLastTarget ? QuatToScaledAxis(part.lastTarget) : QuatToScaledAxis(js.relative));
                put3(js.driveTorque);
                put(js.limitTorque[0]), put(js.limitTorque[1]);
                put(act ? mu.maxTorque : 0.0f), put(act ? mu.hertz : 0.0f), put(act ? mu.ratio : 0.0f), put(act ? static_cast<float>(body.Modes()[i]) : 0.0f);
                put(part.joint.hinge ? 9.0f : js.swingLeft), put(js.twistLeft), put(js.overLimit), put(act ? s.injury[i] : 0.0f);
            } else {
                for (int k = 0; k < 19; ++k) put(0.0f);
            }
            if (n_ == 0 && i == 0) partCols_ = static_cast<int>(rows_.size() - start) - globals_;
        }
        if (n_ == 0) cols_ = static_cast<int>(rows_.size() - start);
        ++n_;
    }

    void End(Simulation& sim, const std::string& outcome) {
        if (!on_) return;
        on_ = false;
        std::FILE* f = std::fopen(path_.c_str(), "wb");
        if (!f) {
            std::fprintf(stderr, "## cannot write %s\n", path_.c_str());
            return;
        }
        const Ragdoll& rd = sim.Player().GetRagdoll();
        std::string    h  = "{\"v\":1,\"hz\":60,\"rows\":" + std::to_string(n_) + ",\"cols\":" + std::to_string(cols_) + ",\"zero\":" + std::to_string(zero_) +
                         ",\"mass\":" + std::to_string(rd.TotalMass()) + ",\"outcome\":\"" + outcome + "\"," + meta_ + ",";
        h += "\"globals\":[\"t\",\"state\",\"mode\",\"modeT\",\"hp\",\"rootx\",\"rooty\",\"rootz\",\"yaw\",\"comx\",\"comy\",\"comz\",\"cvx\",\"cvy\",\"cvz\","
             "\"cpx\",\"cpz\",\"cpOut\",\"supx\",\"supz\",\"tilt\",\"hips\",\"plantL\",\"plantR\",\"gapL\",\"gapR\",\"swing\",\"phase\",\"steps\","
             "\"react\",\"rdx\",\"rdz\",\"assist\",\"strength\",\"crouch\",\"flinch\",\"guard\",\"givex\",\"givez\",\"shifting\",\"supTp\",\"supTc\","
             "\"prop\",\"px\",\"py\",\"pz\",\"pvx\",\"pvy\",\"pvz\",\"poseSpeed\",\"reachL\",\"reachR\",\"rise\"],";
        h += "\"partCols\":[\"bx\",\"by\",\"bz\",\"qw\",\"qx\",\"qy\",\"qz\",\"cx\",\"cy\",\"cz\",\"vx\",\"vy\",\"vz\",\"wx\",\"wy\",\"wz\",\"touch\","
             "\"jx\",\"jy\",\"jz\",\"tx\",\"ty\",\"tz\",\"ux\",\"uy\",\"uz\",\"ls\",\"lt\",\"mx\",\"hz\",\"zr\",\"dm\",\"sl\",\"tl\",\"ov\",\"inj\"],";
        h += "\"parts\":[";
        for (int i = 0; i < Ragdoll::PartCount; ++i) {
            const RagdollPart& part = rd.Parts()[static_cast<size_t>(i)];
            char               b[256];
            std::snprintf(b, sizeof b, "%s{\"name\":\"%s\",\"parent\":%d,\"mass\":%.3f,\"hinge\":%d,\"shape\":%d,\"half\":[%.3f,%.3f,%.3f],\"radius\":%.3f,\"height\":%.3f}",
                          i ? "," : "", RagdollPartName(i), part.parent, part.mass, part.joint.hinge ? 1 : 0, static_cast<int>(part.shape.type), part.shape.half.x,
                          part.shape.half.y, part.shape.half.z, part.shape.radius, part.shape.height);
            h += b;
        }
        h += "]}\n";
        std::fwrite(h.data(), 1, h.size(), f);
        std::fwrite(rows_.data(), sizeof(float), rows_.size(), f);
        std::fclose(f);
    }

   private:
    bool               on_ = false;
    std::string        path_, meta_;
    std::vector<float> rows_;
    int                n_ = 0, cols_ = 0, globals_ = 0, partCols_ = 0, prop_ = -1;
    float              time_ = 0.0f, zero_ = 0.0f, yaw0_ = 0.0f;
    glm::vec3          origin_{0.0f};
    glm::quat          toChar_{1.0f, 0.0f, 0.0f, 0.0f};
};

}  // namespace kit
