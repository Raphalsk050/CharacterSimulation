// Picking things up where they lie in the level: off tables of three heights, off the floor, off
// a pile of crates and from on top of things. Each case starts the player a step or two off with
// the crosshair on the thing and presses interact once; every tick is measured: how the body gets
// there, whether an arm or the body goes through the table or the crates, how the thing comes into
// the hand, and what else it knocks about.
//
// LOCO_PICK_TRACE=<part of a case's name> prints that case tick by tick.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "TestKit.h"

using namespace kit;

namespace {

constexpr int kSolid = Layer::Static | Layer::Walkway | Layer::Prop;

void LookAtPoint(Simulation& sim, const glm::vec3& target) {
    const glm::vec3 d = target - sim.Camera().Position();
    sim.Camera().SetAngles(YawOf(d), std::atan2(d.y, glm::length(Flatten(d))));
}

// The prop lying nearest a point (-1: none within 0.3 m).
int PropNear(Simulation& sim, const glm::vec3& at) {
    int   best = -1;
    float most = 0.3f;
    for (int i = 0; i < static_cast<int>(sim.Props().size()); ++i) {
        const Prop& p = sim.Props()[i];
        if (p.body < 0) continue;
        const float d = glm::distance(sim.Physics().GetPose(p.body).pos, at);
        if (d < most) most = d, best = i;
    }
    return best;
}

// Something solid on the way from a to b, other than the body `skip`.
bool Through(Simulation& sim, const glm::vec3& a, const glm::vec3& b, int skip) {
    if (glm::distance(a, b) < 1e-3f) return false;
    RayHit hit;
    return sim.Physics().Raycast(a, b, hit, kSolid, skip);
}

struct PickCase {
    const char* label;
    glm::vec3   at;    // where the thing lies
    glm::vec3   from;  // where the player stands to begin with (feet)
    bool        spawnCan = false;  // a can put there for the case
};

struct PickResult {
    bool  taken = false, right = false, candidate = false;
    float approachEnd = -1.0f, grab = -1.0f, done = -1.0f;
    float gapAtGrab = 9.0f, gapLeast = 9.0f, intoHandStep = 0.0f, objectSpeed = 0.0f;
    int   armThrough = 0, bodyThrough = 0, ticks = 0;
    float othersMoved = 0.0f, headLeast = 9.0f, leanMost = 0.0f, sinkMost = 0.0f, shiftMost = 0.0f, holdMost = 0.0f;
    float accel99 = 0.0f, accelMax = 0.0f, slide95 = 0.0f;
    std::string firstArm, firstBody;
};

PickResult PickOne(Simulation& sim, const PickCase& pc, bool trace) {
    PickResult res;
    sim.Reset();
    Character& p = sim.Player();
    int        target = -1;
    if (pc.spawnCan) {
        target = sim.AddProp(PropLibrary::Can(), {pc.at, kQuatIdentity});
    } else {
        target = PropNear(sim, pc.at);
    }
    if (target < 0) return res;
    const glm::vec3 lies = sim.Physics().GetPose(sim.Props()[target].body).pos;
    sim.TeleportPlayer(pc.from, YawOf(Flatten(lies - pc.from)));
    Run(sim, 0.5f, nullptr);  // (things settle; the body stands)
    // What else lies near it, and where.
    std::vector<int>       others;
    std::vector<glm::vec3> was;
    for (int i = 0; i < static_cast<int>(sim.Props().size()); ++i) {
        const Prop& q = sim.Props()[i];
        if (i == target || q.body < 0) continue;
        const glm::vec3 at = sim.Physics().GetPose(q.body).pos;
        if (glm::distance(at, lies) < 2.5f) others.push_back(i), was.push_back(at);
    }
    // Looked at for a moment, as a player does before pressing the key (and kept looked at).
    const auto look = [&] { LookAtPoint(sim, sim.Physics().GetPose(sim.Props()[target].body).pos); };
    Run(sim, 0.3f, [&](float) {
        look();
        return PlayerControls{};
    });
    res.candidate = p.PickupCandidate() == target;
    const auto& m = p.Skel().Map();
    Recorder    rec;
    glm::vec3   relWas(0.0f);
    bool        relKnown = false;
    const int   targetBody = sim.Props()[target].body;
    Run(sim, 3.2f, [&](float t) {
        if (sim.Props()[target].heldBy < 0) look();
        PlayerControls c;
        c.interact = t < kDt * 0.5f;
        return c;
    }, &rec, [&](float t) {
        ++res.ticks;
        const Character::ReachState rs = p.Reach();
        if (res.ticks == 1) res.right = rs.prop == target;
        const Prop&     q    = sim.Props()[target];
        const glm::vec3 obj  = sim.Physics().GetPose(q.body).pos;
        const glm::vec3 grip = sim.Physics().GetPose(q.body).Apply(q.def.grip);
        const Side      hand = static_cast<Side>(rs.hand);
        const glm::vec3 palm = p.PalmWorld(hand);
        const float     gap  = rs.prop >= 0 ? rs.gap : glm::distance(grip, palm);  // (a crate: both hands, each to its side)
        if (rs.prop >= 0 && !rs.approach && res.approachEnd < 0.0f) res.approachEnd = t;
        if (q.heldBy < 0) res.gapLeast = std::min(res.gapLeast, gap);
        if (q.heldBy >= 0 && res.grab < 0.0f) res.grab = t, res.gapAtGrab = gap;
        if (res.grab >= 0.0f && rs.prop < 0 && res.done < 0.0f) res.done = t;
        // Into the hand: how far the thing moves, in the hand's frame, in a tick.
        if (q.heldBy >= 0) {
            const glm::vec3 rel = obj - palm;
            if (relKnown) res.intoHandStep = std::max(res.intoHandStep, glm::distance(rel, relWas));
            relWas = rel, relKnown = true;
        }
        res.objectSpeed = std::max(res.objectSpeed, glm::length(sim.Physics().LinearVelocity(q.body)));
        // The arm through something (shoulder, elbow, wrist, palm), the body through something.
        const int  skip = q.heldBy >= 0 ? -1 : targetBody;
        bool       arm  = false;
        const glm::vec3 sh = p.BoneWorld(m.upperArm[hand]).pos, el = p.BoneWorld(m.lowerArm[hand]).pos, wr = p.BoneWorld(m.hand[hand]).pos;
        arm = Through(sim, sh, el, skip) || Through(sim, el, wr, skip) || Through(sim, wr, palm, skip);
        if (rs.prop >= 0 && sim.Props()[target].def.carry == CarryKind::TwoHand) {
            const Side o = hand == kLeft ? kRight : kLeft;
            arm = arm || Through(sim, p.BoneWorld(m.upperArm[o]).pos, p.BoneWorld(m.lowerArm[o]).pos, skip) || Through(sim, p.BoneWorld(m.lowerArm[o]).pos, p.BoneWorld(m.hand[o]).pos, skip);
        }
        const glm::vec3 centre = p.Position() + kUp * 0.9f;
        const bool      body   = Through(sim, centre, p.HeadWorld(), skip) || Through(sim, centre, p.ChestWorld(), skip) || Through(sim, centre, p.BoneWorld(m.hips).pos, skip);
        char at[48];
        std::snprintf(at, sizeof(at), "%.2f s", t);
        if (arm && res.armThrough++ == 0) res.firstArm = at;
        if (body && res.bodyThrough++ == 0) res.firstBody = at;
        res.headLeast = std::min(res.headLeast, p.HeadWorld().y - p.Position().y);
        res.leanMost  = std::max(res.leanMost, rs.lean);
        res.sinkMost  = std::max(res.sinkMost, rs.sink);
        res.shiftMost = std::max(res.shiftMost, rs.shift);
        res.holdMost  = std::max(res.holdMost, rs.hold);
        for (size_t k = 0; k < others.size(); ++k) res.othersMoved = std::max(res.othersMoved, glm::distance(sim.Physics().GetPose(sim.Props()[others[k]].body).pos, was[k]));
        if (trace && (res.ticks % 2 == 1)) {
            const glm::vec3 f   = p.Forward();
            const glm::vec3 rel = palm - p.Position();
            const char*     ph  = rs.prop < 0 ? (q.heldBy >= 0 ? "held" : "-   ") : rs.approach ? "walk" : rs.grabbed ? "back" : "reach";
            const glm::vec3 tgt = p.Debug().handTarget[hand];
            const auto fwd = [&](int bone) { return glm::dot(Flatten(p.BoneWorld(bone).pos - p.Position()), f); };
            std::printf("## %5.2f %-5s w %.2f t %.2f gap %.3f palm(fwd %.2f up %.2f) lean %.2f sink %.2f shift %.2f hold %.2f head %.2f speed %.2f obj %.2f | herr %.3f tgt-palm %.3f tgt-grip %.3f sh(fwd %.2f up %.2f) feet(%.2f %.2f) hips(%.2f %.2f) head(%.2f) %s%s\n", t, ph, rs.weight, rs.t, gap,
                        glm::dot(Flatten(rel), f), rel.y, rs.lean, rs.sink, rs.shift, rs.hold, p.HeadWorld().y - p.Position().y, glm::length(Flatten(p.Velocity())), obj.y,
                        p.Metrics().handError[hand], glm::distance(tgt, palm), glm::distance(tgt, grip), glm::dot(Flatten(sh - p.Position()), f), sh.y - p.Position().y,
                        fwd(m.foot[0]), fwd(m.foot[1]), fwd(m.hips), p.BoneWorld(m.hips).pos.y - p.Position().y, glm::dot(Flatten(p.HeadWorld() - p.Position()), f), arm ? "ARM " : "", body ? "BODY" : "");
        }
    });
    res.taken    = p.Holds(target);
    res.accel99  = rec.poseAccel.Pct(0.99f);
    res.accelMax = rec.poseAccel.Max();
    res.slide95  = rec.slide.Pct(0.95f);
    return res;
}

void PickupLab(Simulation& sim, Report& r) {
    // The pick-up station (marker "pickup"): tables at 0.45, 0.80 and 1.12 m, things on the floor
    // in front of them. The physics pile: a pyramid of crates, two big crates one on the other. The
    // range: a crate on two barrels.
    const float x = 9.0f, z = -7.0f;
    const PickCase cases[] = {
        {"table 0.80: can", {x + 0.15f, 0.87f, z}, {x + 0.15f, 0.0f, z + 1.15f}},
        {"table 0.80: bottle", {x + 0.5f, 0.94f, z + 0.1f}, {x + 0.5f, 0.0f, z + 1.15f}},
        {"table 0.80: box at the back", {x + 0.5f, 0.90f, z - 0.25f}, {x + 0.5f, 0.0f, z + 1.15f}},
        {"table 0.80: pistol", {x - 0.5f, 0.83f, z}, {x - 0.5f, 0.0f, z + 1.15f}},
        {"table 0.45: ball", {x - 3.3f, 0.57f, z}, {x - 3.3f, 0.0f, z + 1.1f}},
        {"table 0.45: brick", {x - 2.7f, 0.49f, z}, {x - 2.7f, 0.0f, z + 1.1f}},
        {"table 1.12: rifle", {x + 3.2f, 1.15f, z}, {x + 3.2f, 0.0f, z + 1.1f}},
        {"table 1.12: can", {x + 3.6f, 1.19f, z + 0.2f}, {x + 3.6f, 0.0f, z + 1.2f}},
        {"floor: ball", {x - 1.5f, 0.12f, z + 1.2f}, {x - 1.5f, 0.0f, z + 2.3f}},
        {"floor: brick", {x - 0.8f, 0.04f, z + 1.3f}, {x - 0.8f, 0.0f, z + 2.4f}},
        {"floor: bottle", {x + 1.4f, 0.14f, z + 1.2f}, {x + 1.4f, 0.0f, z + 2.3f}},
        {"floor: small box", {x + 0.4f, 0.10f, z + 1.4f}, {x + 0.4f, 0.0f, z + 2.5f}},
        {"floor: crate", {x + 2.2f, 0.19f, z + 1.6f}, {x + 2.2f, 0.0f, z + 2.8f}},
        {"pile: top crate", {-0.04f, 0.92f, 22.0f}, {-0.04f, 0.0f, 20.8f}},
        {"pile: middle crate, one on it", {0.20f, 0.555f, 22.0f}, {0.20f, 0.0f, 20.8f}},
        {"pile: bottom crate at the end", {0.44f, 0.19f, 22.0f}, {0.44f, 0.0f, 20.8f}},
        {"on top: crate on two barrels", {-15.2f, 1.08f, -20.3f}, {-15.2f, 0.0f, -19.1f}},
        {"on top: can on the big crates (1.9 m)", {3.0f, 1.91f, 21.75f}, {3.0f, 0.0f, 20.9f}, true},
    };
    const char* want = std::getenv("LOCO_PICK_TRACE");
    for (const PickCase& pc : cases) {
        const bool trace = want && std::strstr(pc.label, want);
        if (trace) std::printf("## ---- %s\n", pc.label);
        const PickResult res = PickOne(sim, pc, trace);
        char line[400];
        std::snprintf(line, sizeof(line),
                      "%-38s %s%s walk %.2f grab %.2f done %.2f | gap %.3f least %.3f hold %.2f | into hand %.3f/tick obj %.1f m/s | arm thru %3d (%s) body thru %3d (%s) | others %.2f m | head %.2f lean %.2f sink %.2f shift %.2f | acc99 %4.0f max %5.0f slide %.2f",
                      pc.label, res.taken ? "TAKEN" : "not  ", res.right ? "" : res.candidate ? " (other)" : " (looked-at not the candidate)", res.approachEnd, res.grab, res.done, res.gapAtGrab, res.gapLeast, res.holdMost, res.intoHandStep,
                      res.objectSpeed, res.armThrough, res.firstArm.c_str(), res.bodyThrough, res.firstBody.c_str(), res.othersMoved, res.headLeast, res.leanMost, res.sinkMost, res.shiftMost, res.accel99,
                      res.accelMax, res.slide95);
        r.Summary(line);
    }
}

}  // namespace

std::vector<kit::Scenario> PickupScenarios() {
    return {
        {"pickup_lab", PickupLab},
    };
}
