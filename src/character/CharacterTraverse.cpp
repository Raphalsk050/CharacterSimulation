// Climbing onto things and vaulting over them.
//
// Jump pressed in front of an obstacle: rays find its face, its top and how deep the top is.
// A thin wall up to 1.3 m is hurdled; a ledge up to 1.55 m is mantled; one up to 2.9 m is
// climbed. One of the authored clips for that move is picked by distance, speed and which foot
// leads, and played with the character's root bent to fit the real obstacle:
//   - turned square to the face and slid so the clip's face lands on the real one, the
//     difference blended out before the first touch (hands, or the take-off);
//   - raised or lowered by the real height minus the clip's, while both feet are off the floor;
//   - for a hurdle, carried further by a wall thicker than the clip's gap;
// and the hands put on the real edge with IK while the clip has them resting there.
// The capsule rides with the body (no collisions while it plays) and is set down on top, or on
// the floor behind, when the clip lets locomotion take over.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "character/Character.h"
#include "core/Math.h"
#include "physics/PhysicsWorld.h"

namespace loco {

namespace {
constexpr int   kTraverseMask = Layer::Static | Layer::Vehicle;
constexpr float kProbeReach   = 4.8f;  // far enough for the running clips' first frame
struct KindInfo {
    const char*  name;
    TraverseKind kind;
    float        height;  // the obstacle the clips were made against
};
constexpr KindInfo kKinds[] = {{"mantle", TraverseKind::Mantle, 1.0f}, {"hurdle", TraverseKind::Hurdle, 1.0f}, {"climb", TraverseKind::Climb, 2.5f}};
constexpr const char* kGaits[] = {"stand", "walk", "run"};
}  // namespace

struct Character::ObstacleProbe {
    glm::vec3   hit{0.0f}, normal{0.0f}, lateral{0.0f};  // lateral: the hit point off the line straight out from the feet
    float       dist = 0.0f, height = 0.0f, depth = 0.0f, thick = 0.0f, behind = 0.0f;
    bool        thin = false, roomOnTop = false, roomOver = false, landing = false, headroom = false;
    std::string why;
};

void Character::BuildTraverseMoves() {
    CancelTraverse();
    travMoves_.clear();
    travRejects_.clear();
    Pose pose;
    for (const KindInfo& k : kKinds) {
        for (int g = 0; g < 3; ++g) {
            for (int s = 0; s < 2; ++s) {
              // "trav_mantle_stand_l", and as many more for other heights as the set has
              // ("trav_mantle_stand_l_140"): the new pack makes each climb onto 0.8, 1.4, 1.8, 2.2
              // and 2.95 m, and the one nearest the real height is picked.
              const std::string base = std::string("trav_") + k.name + "_" + kGaits[g] + (s ? "_r" : "_l");
              for (const AnimSlot& as : anims_->Slots()) {
                if (as.name != base && as.name.rfind(base + "_", 0) != 0) continue;
                const std::string& slot = as.name;
                const Clip*        c    = anims_->Get(slot);
                if (!c) continue;
                TraverseMove mv;
                mv.clip = c;
                mv.slot = slot;
                mv.gait = g;
                mv.lead = static_cast<Side>(s);
                // (The set may say what the clip was made against: the new pack's climbs go onto
                // 0.8 and 2.2 m, not Epic's 1.0 and 2.5.)
                const float height = as.obstacle > 0.0f ? as.obstacle : k.height;
                mv.info = AnalyzeTraverse(*c, *sk_, k.kind, height);
                if (!mv.info.ok) {
                    travRejects_.push_back({slot, mv.info.problem});
                    continue;
                }
                // How far the body rises: Epic's clips lift the root bone with it. When the root
                // stays on the floor, the rise is spread over the jump instead.
                const int root = sk_->Root();
                mv.lift.resize(static_cast<size_t>(c->frames));
                float y0 = 0.0f, most = 0.0f;
                for (int f = 0; f < c->frames; ++f) {
                    c->Sample(c->duration * static_cast<float>(f) / static_cast<float>(c->frames - 1), pose, *sk_);
                    float y = pose.local[static_cast<size_t>(root)].pos.y;
                    if (f == 0) y0 = y;
                    mv.lift[static_cast<size_t>(f)] = y - y0;
                    most = std::max(most, std::abs(y - y0));
                }
                if (most < 0.05f) {
                    for (int f = 0; f < c->frames; ++f) {
                        float t = c->duration * static_cast<float>(f) / static_cast<float>(c->frames - 1);
                        mv.lift[static_cast<size_t>(f)] =
                            k.kind == TraverseKind::Hurdle ? 0.0f : height * SmoothStep01(Saturate((t - mv.info.lastOff) / std::max(mv.info.land - mv.info.lastOff, 0.05f)));
                    }
                }
                travMoves_.push_back(std::move(mv));
              }
            }
        }
    }
}

// The way the body goes when it is going anywhere, else the way it faces. (Matched, the body turns
// as its clip turns and trails the way it runs by tens of degrees: probed along the body, a face
// run at was "nothing ahead", and the jump was a plain jump into the wall.)
glm::vec3 Character::Heading() const {
    const glm::vec3 v = Flatten(simVel_);
    return glm::length(v) > 0.8f ? glm::normalize(v) : Forward();
}

bool Character::ProbeObstacle(ObstacleProbe& o) const { return ProbeAt(host_->Physics(), mover_.BodyId(), mover_.Feet(), travBack_ ? DirFromYaw(travSteerYaw_) : Heading(), o); }

// What a move would be over the obstacle the probe found (TraverseKind), or -1 and why not.
int Character::Classify(const ObstacleProbe& o, const char** why) {
    auto no = [&](const char* w) {
        if (why) *why = w;
        return -1;
    };
    if (o.height < 0.45f) return no("low enough to step or jump");
    TraverseKind kind;
    if (o.thin && o.height <= 1.3f) {
        if (!o.landing || !o.roomOver) return no("nowhere to land behind");
        kind = TraverseKind::Hurdle;
    } else if (o.depth < 0.45f) {
        return no("top too narrow to stand on");
    } else if (o.height <= 1.55f) {
        kind = TraverseKind::Mantle;
    } else if (o.height <= 2.95f) {
        kind = TraverseKind::Climb;
    } else {
        return no("too high");
    }
    if (kind != TraverseKind::Hurdle && !o.roomOnTop) return no("no room on top");
    if (!o.headroom) return no("no headroom");
    return static_cast<int>(kind);
}

int Character::ProbeEdge(PhysicsWorld& pw, const glm::vec3& feet, const glm::vec3& fwd, float* height, glm::vec3* face, std::string* why) {
    ObstacleProbe o;
    if (!ProbeAt(pw, -1, feet, fwd, o)) {
        if (why) *why = o.why;
        return -1;
    }
    if (height) *height = o.height;
    if (face) *face = o.hit;
    const char* w    = nullptr;
    const int   kind = Classify(o, &w);
    if (why && w) *why = w;
    return kind;
}

bool Character::ProbeAt(PhysicsWorld& pw, int self, const glm::vec3& feet, const glm::vec3& fwd, ObstacleProbe& o) {
    RayHit          hit;
    // The face: the nearest wall straight ahead at shin, knee or hip height, facing us.
    float best    = 1e9f;
    bool  noClimb = false;
    for (float y : {0.45f, 0.7f, 0.95f}) {
        glm::vec3 a = feet + kUp * y;
        if (pw.Raycast(a, a + fwd * kProbeReach, hit, kTraverseMask, self) && std::abs(hit.normal.y) < 0.35f && glm::dot(Flatten(hit.normal), -fwd) > 0.7f) {
            float d = hit.fraction * kProbeReach;
            if (d < best) {
                best     = d;
                o.hit    = hit.point;
                o.normal = glm::normalize(Flatten(hit.normal));
                noClimb  = hit.tag.noClimb;
            }
        }
    }
    if (best > kProbeReach) {
        o.why = "nothing ahead";
        return false;
    }
    if (noClimb) {
        o.why = "not to be climbed (the edge of the map)";
        return false;
    }
    const glm::vec3 in = -o.normal;  // into the face
    o.dist             = glm::dot(o.hit - feet, in);
    // Everything is measured on the line along the normal through where the forward ray hit:
    // that is where the character goes over (it squares up to the face on the way).
    o.lateral          = Flatten(o.hit - feet) - in * o.dist;
    const glm::vec3 base = feet + o.lateral;  // in front of the face, at the feet's height
    // The floor on the way to the face: the move is made from the feet's height, and a step up on
    // the way (the lower tier of a stand of steps, a block in front of a wall) is one the run-up
    // would run into. A person steps onto it first; from there the face is another move.
    for (float d = 0.15f; d < o.dist - 0.08f; d += 0.1f) {
        const glm::vec3 a = base + in * d;
        if (pw.Raycast(a + kUp * 0.68f, a - kUp * 0.3f, hit, kTraverseMask, self) && hit.point.y - feet.y > 0.25f) {
            o.why = "a step up on the way to it: onto that first";
            return false;
        }
    }
    // How high it goes: the first height at which a ray along the normal gets past the face.
    float open = -1.0f;
    for (float y = 0.45f; y <= 3.31f; y += 0.1f) {
        glm::vec3 a = base + kUp * y;
        if (!pw.Raycast(a, a + in * (o.dist + 0.25f), hit, kTraverseMask, self)) {
            open = y;
            break;
        }
    }
    if (open < 0.0f) {
        o.why = "too high";
        return false;
    }
    // The top, just behind the face.
    glm::vec3 a = base + in * (o.dist + 0.12f) + kUp * (open + 0.05f);
    if (!pw.Raycast(a, a - kUp * (open + 0.3f), hit, kTraverseMask, self) || hit.normal.y < 0.7f) {
        o.why = "no flat top";
        return false;
    }
    o.height        = hit.point.y - feet.y;
    const float top = hit.point.y;
    // How far the top goes on behind the face, at its own height (a step up behind ends it too).
    o.depth     = 3.0f;
    float known = 0.12f;  // as far as it was seen to go on (the depth is where it was first seen not to)
    for (float z : {0.3f, 0.45f, 0.6f, 0.8f, 1.0f, 1.25f, 1.5f, 2.0f, 2.5f, 3.0f}) {
        // A centimetre past each mark: a top that ends right on one (a stair tread 30 cm deep)
        // is seen to end there, not decided by which of the two boxes the ray happens to meet.
        glm::vec3 b    = base + in * (o.dist + z + 0.01f) + kUp * (o.height + 0.4f);
        bool      same = !pw.Raycast(base + in * (o.dist + 0.12f) + kUp * (o.height + 0.4f), b, hit, kTraverseMask, self) &&
                    pw.Raycast(b, b - kUp * 0.55f, hit, kTraverseMask, self) && std::abs(hit.point.y - top) < 0.12f;
        if (!same) {
            o.depth = z;
            break;
        }
        known = z;
    }
    // Between the last mark it went on past and the first it did not, to 2 cm: a 1.6 m tread
    // read as 2.0 m let a walk carry on into the riser of the next.
    for (int i = 0; i < 4 && o.depth < 3.0f; ++i) {
        const float z    = 0.5f * (known + o.depth);
        glm::vec3   b    = base + in * (o.dist + z + 0.01f) + kUp * (o.height + 0.4f);
        bool        same = !pw.Raycast(base + in * (o.dist + 0.12f) + kUp * (o.height + 0.4f), b, hit, kTraverseMask, self) &&
                    pw.Raycast(b, b - kUp * 0.55f, hit, kTraverseMask, self) && std::abs(hit.point.y - top) < 0.12f;
        (same ? known : o.depth) = z;
    }
    // The back face, seen from behind: how thick the thing is where it ends.
    o.thick = o.depth;
    if (o.depth < 1.0f) {
        glm::vec3 b = base + in * (o.dist + 1.6f) + kUp * (o.height - 0.1f);
        if (pw.Raycast(b, base + in * o.dist + kUp * (o.height - 0.1f), hit, kTraverseMask, self)) o.thick = std::max(0.02f, glm::dot(hit.point - base, in) - o.dist);
    }
    o.thin = o.depth < 1.0f && o.thick <= 0.65f;
    if (o.thin) {
        // The floor behind, and the way over.
        glm::vec3 c = base + in * (o.dist + o.thick + 0.9f) + kUp * (o.height + 0.3f);
        if (pw.Raycast(c, c - kUp * (o.height + 1.5f), hit, kTraverseMask, self) && hit.normal.y > 0.7f) {
            o.behind  = hit.point.y - feet.y;
            o.landing = o.behind > -0.6f && o.behind < 0.35f;
        }
        glm::vec3 p0 = base + in * (o.dist - 0.25f) + kUp * (o.height + 0.55f), p1 = base + in * (o.dist + o.thick + 1.0f) + kUp * (o.height + 0.55f);
        o.roomOver   = !pw.SweepSphere(p0, p1, 0.25f, hit, kTraverseMask, self);
    } else {
        // Standing room on top, and the way over the edge at chest height. On a short top (a step
        // of a few tens of centimetres) where a body stands on it, not past it: against whatever
        // ends it, a check reaching to there would decide by the last centimetre.
        glm::vec3 spot = base + in * (o.dist + std::clamp(known - 0.28f, 0.2f, 0.55f)) + kUp * o.height;
        bool      room = !pw.SweepSphere(spot + kUp * 0.35f, spot + kUp * 1.6f, 0.27f, hit, kTraverseMask, self);
        glm::vec3 p0 = base + in * (o.dist - 0.25f) + kUp * (o.height + 0.75f), p1 = spot + kUp * 0.75f;
        o.roomOnTop  = room && !pw.SweepSphere(p0, p1, 0.25f, hit, kTraverseMask, self);
    }
    // Nothing overhead on the way up.
    float     upTo = std::min(o.height + (o.thin ? 0.9f : 1.3f), 4.2f);
    glm::vec3 h0   = feet + kUp * 1.25f;
    o.headroom     = upTo <= 1.3f || !pw.SweepSphere(h0, feet + kUp * upTo, 0.22f, hit, kTraverseMask, self);
    return true;
}

bool Character::TryTraverse(bool fromJump) {
    if (travMoves_.empty() || !tuning.traverse) return false;
    auto refuse = [&](const char* why) {
        travStatus_.why = why;
        if (fromJump) ++travStatus_.refused;
        return false;
    };
    ObstacleProbe o;
    if (!ProbeObstacle(o)) {
        travWant_ = 0.0f;
        return refuse(o.why.c_str());
    }
    const char* why  = nullptr;
    const int   kindI = Classify(o, &why);
    if (kindI < 0) return refuse(why);
    const TraverseKind kind = static_cast<TraverseKind>(kindI);
    const float speed = glm::length(Flatten(simVel_));
    // Met at an angle, or off to the side: square up to the face on the way in first. Up to 25
    // degrees off and square to within 30 cm, a clip that fits now is taken instead and its
    // run-up turns the rest (TraverseRoot): a jog at a wall 20 degrees off squared up so late it
    // was then too close for any clip.
    const float lateral = glm::length(o.lateral);
    const float facing  = glm::dot(Heading(), -o.normal);
    const bool  askew   = lateral > 0.3f || facing < 0.97f;
    auto        squareUp = [&]() {
        if (speed > 0.8f && (fromJump || travWant_ > 0.0f)) {
            if (fromJump) travWant_ = 0.8f;
            travSteer_    = true;
            travSteerYaw_ = YawOf(-o.normal);
            travStatus_.why = "squaring up to the face";
            return true;
        }
        return false;
    };
    if (askew && (lateral > 0.3f || facing < 0.906f)) {
        if (squareUp()) return true;
        if (lateral > 0.6f) return refuse("too far to the side");
    }

    // Pick the clip: the start time whose distance to the face matches ours, then the closest in
    // speed and in where the feet are.
    const auto& m     = sk_->Map();
    int         bestI = -1;
    float       bestCost = 1e9f, bestT = 0.0f, bestResidual = 0.0f, bestRate = 1.0f, bestExit = 0.0f;
    Pose        pose;
    std::vector<Xform> g;
    std::string fit;  // why each one did not fit, for the refusal
    if (fromJump) travStatus_.fitNear.clear();
    auto miss = [&](const TraverseMove& mv, const char* why, float v) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "%s%s %s %.2f", fit.empty() ? "" : "; ", mv.slot.c_str() + 5, why, v);
        fit += buf;
        // Kept across the tries of one request: what stopped a clip once the distance was right.
        if (std::strncmp(why, "off by", 6) != 0 && travStatus_.fitNear.size() < 600) travStatus_.fitNear += buf;
    };
    // Per gait, the clips made for the nearest height come first; one made for another height only
    // if none of those can be played at all. (Run at a 2.5 m wall, the 1.8 m climb fitted the
    // distance a few frames before the 2.2 m one and was taken: stretched up by 0.7 m, the head
    // shot up at 9 m/s.) Still too far for the right one: wait for it.
    // A running clip takes a runner coming in faster than it (the new pack's running climbs
    // start at the first step onto the wall, at 1.6 m/s): the step into the wall is where a run
    // is stopped. A walking one takes a jog as well (the new pack's walks up onto a step go at
    // 1.4 m/s, and its running one cannot stop on a short top). Anything else wants about its
    // own speed.
    auto paceOk = [](int gait, float v, float vc) {
        return gait == 2 ? v >= vc - 2.4f : gait == 1 ? (v - vc <= 3.5f && vc - v <= 2.4f) : std::abs(v - vc) <= 2.4f;
    };
    float nearest[3] = {1e9f, 1e9f, 1e9f};
    for (const TraverseMove& mv : travMoves_) {
        if (mv.info.kind == kind) nearest[mv.gait] = std::min(nearest[mv.gait], std::abs(o.height - mv.info.height));
    }
    bool rightOneAhead = false;
    for (int pass = 0; pass < 2 && bestI < 0 && !rightOneAhead; ++pass)
    for (int i = 0; i < static_cast<int>(travMoves_.size()); ++i) {
        const TraverseMove& mv = travMoves_[static_cast<size_t>(i)];
        if (mv.info.kind != kind) continue;
        if ((std::abs(o.height - mv.info.height) > nearest[mv.gait] + 0.1f) != (pass == 1)) continue;
        const Clip&         c = *mv.clip;
        const TraverseClip& a = mv.info;
        float               tMax = std::max(0.0f, a.align - 0.15f);
        float               t    = 0.0f;
        while (t < tMax && a.FaceDistance(c, t) > o.dist) t += 1.0f / 60.0f;
        t              = std::min(t, tMax);
        float residual = o.dist - a.FaceDistance(c, t);
        float lo = -0.3f, hi = mv.gait == 0 ? 0.45f : 0.5f;
        if (residual < lo || residual > hi) {
            if (pass == 0 && residual > hi && residual < hi + 1.0f && speed > 1.0f && (fromJump || travWant_ > 0.0f)) {
                const float vc0 = glm::length(Flatten(c.RootAt(0.2f).pos - c.RootAt(0.0f).pos)) / 0.2f;
                rightOneAhead |= paceOk(mv.gait, speed, vc0);
            }
            miss(mv, "off by", residual);
            continue;
        }
        // A move that walks on along the top needs the top to go on that far; on a shorter one
        // locomotion takes over early, once both feet are up, before the end of the top.
        float exitT = a.exit;
        if (kind != TraverseKind::Hurdle && o.depth < 3.0f) {
            // The body as far as the middle of a shallow top (a 0.5 m box ended 0.05 m past
            // its face, on the lip), and no toe over the back.
            const float rootTo = o.depth >= 0.4f ? std::max(o.depth - 0.45f, 0.5f * o.depth) : o.depth - 0.45f;
            float       te     = a.land;
            while (te < a.exit && c.RootAt(te).pos.z - a.face < rootTo && a.ToesAt(te) - a.face < o.depth - 0.05f) te += 1.0f / 60.0f;
            if (te < a.land + 0.15f) {
                miss(mv, "top too short", o.depth);
                continue;
            }
            exitT = std::min(a.exit, te);
            // Coming off it at a run, the body needs about a third of a second's worth of the
            // speed to stop: a sprint up onto a step with a wall 1.6 m behind ran into the wall.
            const float d0 = std::max(exitT - 0.05f, 0.0f), d1 = std::min(exitT + 0.05f, c.duration);
            const float vOut = d1 > d0 ? glm::length(Flatten(c.RootAt(d1).pos - c.RootAt(d0).pos)) / (d1 - d0) : 0.0f;
            const float room = o.depth - (c.RootAt(exitT).pos.z - a.face) - 0.3f;
            if (vOut > 3.0f && vOut * 0.35f > room) {
                miss(mv, "no room to stop on it, m/s", vOut);
                continue;
            }
        }
        // Where locomotion takes over must be clear: standing room on the top (or the floor behind
        // a wall), and nothing in the way there at chest height.
        {
            const glm::vec3 base  = mover_.Feet() + o.lateral;
            const glm::vec3 inDir = -o.normal;
            float           along = c.RootAt(exitT).pos.z - a.face + (kind == TraverseKind::Hurdle ? std::max(0.0f, o.thick + 0.05f - (a.back - a.face)) : 0.0f);
            float           level = kind == TraverseKind::Hurdle ? o.behind : o.height;
            glm::vec3       spot  = base + inDir * (o.dist + along) + kUp * level;
            RayHit          hit;
            PhysicsWorld&   pw    = host_->Physics();
            bool ground = pw.Raycast(spot + kUp * 0.4f, spot - kUp * 0.15f, hit, kTraverseMask, mover_.BodyId()) && std::abs(hit.point.y - spot.y) < 0.12f;
            bool room   = !pw.SweepSphere(spot + kUp * 0.35f, spot + kUp * 1.6f, 0.27f, hit, kTraverseMask, mover_.BodyId());
            bool path   = !pw.SweepSphere(base + inDir * (o.dist - 0.25f) + kUp * (o.height + 0.9f), spot + kUp * (std::max(level, o.height) - level + 0.9f), 0.22f, hit,
                                          kTraverseMask, mover_.BodyId());
            if (!ground || !room || !path) {
                miss(mv, !ground ? "no ground at the end, along" : !room ? "no room at the end, along" : "no way to the end, along", along);
                continue;
            }
        }
        float vc = glm::length(Flatten(c.RootAt(std::min(t + 0.1f, c.duration)).pos - c.RootAt(std::max(t - 0.1f, 0.0f)).pos)) /
                   (std::min(t + 0.1f, c.duration) - std::max(t - 0.1f, 0.0f));
        if (!paceOk(mv.gait, speed, vc)) {
            miss(mv, "speed", vc);
            continue;
        }
        // Nor out of it much faster than it went in. (Walked up to a 1 m wall, the running climb
        // took the body over and out at 5.4 m/s, its trailing foot still kicked up 0.6 m behind,
        // and the stop locomotion then played dragged that foot down at 9 m/s.)
        {
            const float rate = mv.gait == 0 ? 1.0f : std::clamp(speed / std::max(vc, 0.5f), 0.85f, 1.2f);
            const float d0 = std::max(exitT - 0.05f, 0.0f), d1 = std::min(exitT + 0.05f, c.duration);
            const float out = d1 > d0 ? glm::length(Flatten(c.RootAt(d1).pos - c.RootAt(d0).pos)) / (d1 - d0) * rate : 0.0f;
            if (out > speed + 2.5f) {
                miss(mv, "out faster than in, m/s", out);
                continue;
            }
        }
        c.Sample(t, pose, *sk_);
        ComputeGlobals(*sk_, pose, g);
        float feetOff = 0.0f;
        for (int s = 0; s < 2; ++s) feetOff += glm::distance(Flatten(g[static_cast<size_t>(m.foot[s])].pos), Flatten(globals_[static_cast<size_t>(m.foot[s])].pos));
        // (And the clip made against the nearest height: a 0.8 m step stretched onto 1.5 m
        // floats up; a 1.4 m clip there does not.)
        float cost = std::abs(residual) * 2.5f + std::abs(speed - vc) * 0.6f + feetOff * 1.2f + std::abs(o.height - a.height) * 2.0f;
        if (cost < bestCost) {
            bestCost     = cost;
            bestI        = i;
            bestT        = t;
            bestResidual = residual;
            bestRate     = mv.gait == 0 ? 1.0f : std::clamp(speed / std::max(vc, 0.5f), 0.85f, 1.2f);
            bestExit     = exitT;
        }
    }
    if (bestI < 0) {
        // A few degrees off and nothing fits yet: square up on the way in after all.
        if (askew && squareUp()) return true;
        // Running up to it from further than any clip that suits the speed starts: wait a moment
        // for the distance to come right. Otherwise nothing will fit: a plain jump.
        bool tooFar = rightOneAhead;
        for (const TraverseMove& mv : travMoves_) {
            if (mv.info.kind != kind) continue;
            float vc0 = glm::length(Flatten(mv.clip->RootAt(0.2f).pos - mv.clip->RootAt(0.0f).pos)) / 0.2f;
            const bool pace = paceOk(mv.gait, speed, vc0);
            if (pace && o.dist > mv.info.FaceDistance(*mv.clip, 0.0f) + 0.5f) tooFar = true;
        }
        if (fromJump && speed > 1.0f && tooFar) {
            travWant_       = 0.6f;
            travStatus_.why = "waiting for the distance";
            return true;
        }
        // Standing right against it: every clip begins further off than this (its spring at the
        // wall needs the room). A step back, then it fits.
        bool tooNear = false;
        for (const TraverseMove& mv : travMoves_) {
            if (mv.info.kind != kind || mv.gait != 0) continue;
            if (o.dist - mv.info.FaceDistance(*mv.clip, std::max(0.0f, mv.info.align - 0.15f)) < -0.3f) tooNear = true;
        }
        if (tooNear && speed < 1.5f && (fromJump || travBack_)) {
            if (fromJump) travWant_ = 1.5f;
            travBack_       = true;
            travSteerYaw_   = YawOf(-o.normal);
            travStatus_.why = "a step back to make room";
            return true;
        }
        travStatus_.fit = fit;
        if (travWant_ > 0.0f) return false;
        return refuse("no clip fits the distance and speed");
    }

    // Start it.
    const TraverseMove& mv = travMoves_[static_cast<size_t>(bestI)];
    const TraverseClip& a  = mv.info;
    const glm::vec3     in = -o.normal;
    const glm::vec3     feet = mover_.Feet();
    travMove_    = bestI;
    travWant_    = 0.0f;
    travYaw_     = YawOf(in);
    travOrigin_  = feet + o.lateral + in * (o.dist - a.face);  // the clip's face on the real one, where the ray hit
    RootSample rs = mv.clip->RootAt(bestT);
    glm::vec3  p0 = travOrigin_ + YawQuat(travYaw_) * rs.pos;
    travCorr_    = Flatten(feet - p0);
    travYawCorr_ = AngleDiff(yaw_, travYaw_ + rs.yaw);
    travY0_      = feet.y;
    travDh_      = o.height - a.height;
    travExtra_   = kind == TraverseKind::Hurdle ? std::max(0.0f, o.thick + 0.05f - (a.back - a.face)) : 0.0f;
    travLandDy_  = kind == TraverseKind::Hurdle ? o.behind : 0.0f;
    travPrevRoot_ = feet;
    travSteer_    = false;
    travBack_     = false;
    travExit_     = bestExit;

    TraverseStatus& st = travStatus_;
    st.active   = true;
    st.kind     = kind;
    st.slot     = mv.slot;
    st.height   = o.height;
    st.dist     = o.dist;
    st.depth    = o.depth;
    st.thick    = o.thick;
    st.behind   = o.behind;
    st.residual = bestResidual;
    st.rate     = bestRate;
    st.tStart   = bestT;
    st.normal   = o.normal;
    st.edge     = feet + o.lateral + in * o.dist + kUp * o.height;
    st.why.clear();
    st.fit.clear();
    ++st.started;

    mover_.SetEnabled(false);
    // (Out of a sprint a little sooner: what is left of the stride is still in the legs when the
    // knee comes up to the edge, 0.2 s in, and the feet's guard over the edge threw it clear, at
    // 3200 rad/s^2; at 0.20 s, 3360.)
    StartAction(kind == TraverseKind::Hurdle ? ActionKind::Vault : ActionKind::Climb, mv.clip, mv.gait == 2 ? 0.10f : 0.15f);
    actionTime_ = bestT;
    actionRate_ = bestRate;
    return true;
}

float Character::TraverseLift(float t) const {
    if (travMove_ < 0) return 0.0f;
    const TraverseMove& mv = travMoves_[static_cast<size_t>(travMove_)];
    if (mv.lift.empty()) return 0.0f;
    float x  = Saturate(t / mv.clip->duration) * static_cast<float>(mv.lift.size() - 1);
    int   i  = std::min(static_cast<int>(x), static_cast<int>(mv.lift.size()) - 2);
    float fr = x - static_cast<float>(i);
    return glm::mix(mv.lift[static_cast<size_t>(i)], mv.lift[static_cast<size_t>(i + 1)], fr);
}

Xform Character::TraverseRoot(float t) const {
    const TraverseMove& mv = travMoves_[static_cast<size_t>(travMove_)];
    const TraverseClip& a  = mv.info;
    RootSample          rs = mv.clip->RootAt(t);
    const float         t0 = travStatus_.tStart;
    const float         s  = SmoothStep01(Saturate((t - t0) / std::max(a.align - t0, 0.1f)));
    glm::vec3           local = rs.pos;
    if (a.kind == TraverseKind::Hurdle) local.z += travExtra_ * SmoothStep01(Saturate((t - a.lastOff) / std::max(a.land - a.lastOff, 0.05f)));
    glm::vec3 pos = travOrigin_ + YawQuat(travYaw_) * local + travCorr_ * (1.0f - s);
    // Higher than the clip's: the push starts with the first foot leaving. Lower: once both are
    // off, except that the hands going down onto a lower top take the body down a little with
    // them first (the legs bend; see TraverseFeet).
    auto  ramp = [](float t, float a0, float a1) { return SmoothStep01(Saturate((t - a0) / std::max(a1 - a0, 0.05f))); };
    // (A running clip is already off the floor between strides: it can start a little sooner.)
    float w0   = travDh_ > 0.0f ? std::max(t0, a.firstOff - (mv.gait == 2 ? 0.2f : 0.1f)) : a.lastOff;
    float up;
    if (a.kind == TraverseKind::Hurdle) {
        float fall = ramp(t, a.apex, a.land);
        up         = travDh_ * (ramp(t, w0, std::max(a.rise, w0 + 0.15f)) - fall) + travLandDy_ * fall;
    } else {
        float early = 0.0f, hand = 1e9f;
        for (const TraverseHand& h : a.hand) {
            if (h.t0 >= 0.0f && h.t0 < a.lastOff + 0.1f) hand = std::min(hand, h.t0);
        }
        // (Up to 0.15 m: 0.3, a walking mantle onto a top 0.3 m lower than its own took the body
        // down that far in a quarter second with both feet still on the floor, and the knees
        // folded at 6000 rad/s^2.)
        if (travDh_ < 0.0f && hand < 1e8f) early = std::max(travDh_, -0.15f);
        // Higher: done by 75 % of the way, so the knee driving up onto the top clears the edge.
        float w1 = travDh_ > 0.0f ? w0 + 0.75f * (a.rise - w0) : a.rise;
        up       = early * ramp(t, std::max(t0, hand - 0.35f), hand) + (travDh_ - early) * ramp(t, w0, w1);
    }
    pos.y = travY0_ + up + TraverseLift(t);
    return {pos, YawQuat(travYaw_ + rs.yaw + travYawCorr_ * (1.0f - s))};
}

void Character::UpdateTraverse(float dt) {
    const TraverseMove& mv = travMoves_[static_cast<size_t>(travMove_)];
    // Played faster or slower to meet the run-up's speed, then at its own pace once off the
    // floor: sped up, the drop off a vault fell at 1.4 g (the head at 7 m/s).
    actionRate_ = glm::mix(travStatus_.rate, 1.0f, SmoothStep01(Saturate((actionTime_ - mv.info.lastOff) / 0.3f)));
    actionTime_ += dt * actionRate_;
    float t    = std::min(actionTime_, mv.clip->duration);
    Xform root = TraverseRoot(t);
    mover_.Teleport(root.pos);
    yaw_          = YawOfQuat(root.rot);
    yawVel_       = 0.0f;
    simVel_       = Flatten(root.pos - travPrevRoot_) / dt;
    simAcc_       = glm::vec3(0.0f);
    travPrevRoot_ = root.pos;
    if (actionTime_ >= travExit_) EndTraverse();
}

float Character::TraverseHandTarget(Side s, glm::vec3& wristWorld) const {
    if (travMove_ < 0) return 0.0f;
    const TraverseMove& mv = travMoves_[static_cast<size_t>(travMove_)];
    const TraverseHand& h  = mv.info.hand[s];
    if (h.t0 < 0.0f) return 0.0f;
    // Only on the real top: not past a thin wall's back, nor past where a ledge ends.
    float past = h.wrist.z - mv.info.face;
    if (past > (mv.info.kind == TraverseKind::Hurdle ? travStatus_.thick : travStatus_.depth) - 0.03f) return 0.0f;
    const float t = actionTime_;
    float       w = t < h.t0 ? Saturate((t - (h.t0 - 0.12f)) / 0.12f) : t <= h.t1 ? 1.0f : 1.0f - Saturate((t - h.t1) / 0.15f);
    if (w <= 0.0f) return 0.0f;
    wristWorld   = travOrigin_ + YawQuat(travYaw_) * glm::vec3(h.wrist.x, 0.0f, h.wrist.z);
    wristWorld.y = travY0_ + h.wrist.y + travDh_;
    return SmoothStep01(w);
}

void Character::EndTraverse() {
    const TraverseMove& mv = travMoves_[static_cast<size_t>(travMove_)];
    const float         t  = std::min(actionTime_, mv.clip->duration);
    const Xform         root = TraverseRoot(t);
    glm::vec3           feet = root.pos;
    RayHit              hit;
    if (host_->Physics().Raycast(feet + kUp * 0.5f, feet - kUp * 0.6f, hit, kTraverseMask | Layer::Walkway, mover_.BodyId()) && hit.normal.y > 0.6f) feet.y = hit.point.y;
    // The root moves by the snap to the ground: the last poses move the other way, so the blend
    // into locomotion starts from where the body really is.
    const float shift = feet.y - root.pos.y;
    const int   rootBone = sk_->Root();
    prevPose_.local[static_cast<size_t>(rootBone)].pos.y -= shift;
    prevPrevPose_.local[static_cast<size_t>(rootBone)].pos.y -= shift;
    const float d  = 0.05f;
    RootSample  r0 = mv.clip->RootAt(std::max(t - d, 0.0f)), r1 = mv.clip->RootAt(std::min(t + d, mv.clip->duration));
    glm::vec3   v  = YawQuat(travYaw_) * (r1.pos - r0.pos) / (2.0f * d) * actionRate_;
    // Up on a short top with nothing pushing on: the body stops on it, as anyone would, not carried
    // off the far side by the stride the clip ends in. No faster than it can still stop in the room
    // left before the end (the gait's own braking takes about a third of a second's worth of it).
    const bool stopOnTop = mv.info.kind != TraverseKind::Hurdle && !moveHeld_ && travStatus_.depth < 3.0f;
    if (stopOnTop) {
        const float along = glm::dot(Flatten(feet - travStatus_.edge), -travStatus_.normal);
        const float most  = std::max(travStatus_.depth - along - 0.3f, 0.0f) / 0.35f;
        const float speed = glm::length(Flatten(v));
        if (speed > most) v *= most / std::max(speed, 1e-4f);
    }
    // Where the clip has the feet and which way they are going: the gait carries on from there.
    // (Started at whatever phase it was left in, a foot was flung ahead and drawn back.)
    {
        std::vector<Xform> now, before;
        ComputeGlobals(*sk_, prevPose_, now);
        ComputeGlobals(*sk_, prevPrevPose_, before);
        for (int s = 0; s < 2; ++s) {
            const size_t f   = static_cast<size_t>(sk_->Map().foot[s]);
            matchFeet_[s]    = now[f].pos;
            matchFootVel_[s] = (now[f].pos - before[f].pos) * 60.0f;
        }
    }
    CancelTraverse();
    mover_.SetEnabled(true);
    mover_.Teleport(feet);
    simVel_ = Flatten(v);
    simAcc_ = glm::vec3(0.0f);
    // Coming out on the move the gait takes over mid-stride; coming out at a standstill it sets
    // off like any other start.
    const bool onTheMove = glm::length(simVel_) > 0.8f;
    matchGait_ = onTheMove;
    wasMoving_ = onTheMove && wasMoving_;
    followVel_ = simVel_;
    followT_   = onTheMove && !stopOnTop ? 0.22f : 0.0f;
    action_ = ActionKind::None;
    SetState(BodyState::Locomotion);
    TransitionNow(0.2f);
}

void Character::CancelTraverse() {
    travMove_          = -1;
    travWant_          = 0.0f;
    travSteer_         = false;
    travStatus_.active = false;
}

// No foot below what it stands over: the floor in front of the face, the top over it, the floor
// behind a wall. Lowering the body for a lower top bends the knees instead of sinking the feet.
void Character::TraverseFeet() {
    if (travMove_ < 0) return;
    const TraverseMove& mv = travMoves_[static_cast<size_t>(travMove_)];
    const auto&         m  = sk_->Map();
    const Xform         W  = World();
    const glm::vec3     in = -travStatus_.normal;
    const float         y0 = travY0_, top = travY0_ + travStatus_.height;
    const float         span = mv.info.kind == TraverseKind::Hurdle ? travStatus_.thick : travStatus_.depth;
    for (int s = 0; s < 2; ++s) {
        glm::vec3 ankle = W.Apply(globals_[static_cast<size_t>(m.foot[s])].pos);
        float     past  = glm::dot(ankle - travStatus_.edge, in);
        float     floor = past < -0.04f ? y0 : past <= span + 0.04f ? top : (mv.info.kind == TraverseKind::Hurdle ? y0 + travStatus_.behind : top);
        float     least = floor + sk_->AnkleHeight(static_cast<Side>(s)) - 0.005f;
        float     lift  = least - ankle.y;
        // The ball of the foot as well, over the top with the heel still in front of the face (a
        // vault that steps up onto the edge put the toes 6 cm into it).
        if (m.toe[s] >= 0) {
            glm::vec3 toe     = W.Apply(globals_[static_cast<size_t>(m.toe[s])].pos);
            float     toePast = glm::dot(toe - travStatus_.edge, in);
            if (toePast >= -0.02f && toePast <= span + 0.02f) lift = std::max(lift, top + 0.02f - toe.y);
        }
        if (lift <= 0.0f) continue;
        glm::vec3 target = W.Inverse().Apply(ankle + kUp * lift);
        glm::vec3 pole   = CurrentPole(globals_, m.thigh[s], m.calf[s], m.foot[s], kFwd);
        SolveTwoBone(*sk_, pose_, globals_, m.thigh[s], m.calf[s], m.foot[s], target, pole, 1.0f);
    }
    // Nor an elbow: a forearm resting on the top sank 2 cm into it (the pack's tall climbs). The
    // upper arm swings up about the shoulder.
    for (int s = 0; s < 2; ++s) {
        glm::vec3 elbow = W.Apply(globals_[static_cast<size_t>(m.lowerArm[s])].pos);
        float     past  = glm::dot(elbow - travStatus_.edge, in);
        float     least = top + 0.01f;
        if (past < -0.03f || past > span + 0.03f || elbow.y >= least || elbow.y < top - 0.4f) continue;
        const glm::vec3 shoulder = globals_[static_cast<size_t>(m.upperArm[s])].pos;
        const glm::vec3 from     = globals_[static_cast<size_t>(m.lowerArm[s])].pos - shoulder;
        const glm::vec3 to       = W.Inverse().Apply(elbow + kUp * (least - elbow.y)) - shoulder;
        RotateGlobal(*sk_, pose_, globals_, m.upperArm[s], FromTo(from, to));
    }
    // Nor a hand inside it: a clip made for a lower top swings the hands through the edge of a
    // higher one. They brush over it instead.
    for (int s = 0; s < 2; ++s) {
        glm::vec3 wrist = W.Apply(globals_[static_cast<size_t>(m.hand[s])].pos);
        float     past  = glm::dot(wrist - travStatus_.edge, in);
        float     least = top + 0.04f;
        if (past < -0.03f || past > span + 0.03f || wrist.y >= least || wrist.y < top - 0.6f) continue;
        glm::vec3 target = W.Inverse().Apply(wrist + kUp * (least - wrist.y));
        glm::vec3 pole   = CurrentPole(globals_, m.upperArm[s], m.lowerArm[s], m.hand[s], -kUp);
        SolveTwoBone(*sk_, pose_, globals_, m.upperArm[s], m.lowerArm[s], m.hand[s], target, pole, 1.0f);
    }
}

}  // namespace loco
