// Climbing and vaulting on the course along the gym's north wall (Level.cpp, section 12): every
// lane at every speed it makes sense at, each measured the same way:
//   - the right move started (mantle, hurdle, climb), or none where none fits;
//   - where it ends: feet on the real top (or on the floor behind a wall), past the face, and
//     still there a second later;
//   - hands on the real edge while the clip has them resting (IK error);
//   - no part of the body inside the obstacle (the deepest any bone sphere went in);
//   - no pops: pose acceleration, and how fast the head moved up or down.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "TestKit.h"
#include "world/Level.h"
#include "world/Props.h"

using namespace kit;

namespace {

enum Gait { Stand, Walk, Jog, Sprint };
const char* GaitName(Gait g) { return g == Stand ? "stand" : g == Walk ? "walk" : g == Jog ? "jog" : "sprint"; }

struct LaneSpec {
    const char* lane;
    float       height, depth;
    int         expect;  // TraverseKind, or -1: no move (a plain jump, or nothing)
};
constexpr float kFace = 34.0f;  // every lane's front face (Level.cpp)
constexpr int   kMantle = static_cast<int>(TraverseKind::Mantle), kHurdle = static_cast<int>(TraverseKind::Hurdle), kClimb = static_cast<int>(TraverseKind::Climb);

// How deep a ball of radius r at p is inside a box (0 outside).
float DepthIn(const LevelBox& b, const glm::vec3& p, float r) {
    glm::vec3 l = glm::conjugate(b.rot) * (p - b.center);
    float     d = 1e9f;
    for (int i = 0; i < 3; ++i) d = std::min(d, b.half[i] + r - std::abs(l[i]));
    return std::max(d, 0.0f);
}

// True on the one tick nearest `at` (a script's t is a sum of ticks, never exactly `at`).
bool Once(float t, float at) { return t >= at - kDt * 0.5f && t < at + kDt * 0.5f; }

// Everything solid in a lane past its start line.
std::vector<const LevelBox*> LaneBoxes(Simulation& sim, float laneX) {
    std::vector<const LevelBox*> boxes;
    for (const LevelBox& b : sim.GetLevel().boxes) {
        if (b.collide && !b.walkway && std::abs(b.center.x - laneX) < 1.7f && b.center.z > kFace - 1.0f && b.center.z < kFace + 6.0f) boxes.push_back(&b);
    }
    return boxes;
}

// Runs at a lane the way RunLane does, until the move has gone `at` seconds (or never starts).
bool RunUpTo(Simulation& sim, const char* lane, Gait g, float at) {
    sim.TeleportPlayerTo(std::string("trav_") + lane + (g == Stand ? "_near" : ""));
    Run(sim, 0.6f, nullptr);
    Character&  c      = sim.Player();
    const int   before = c.Traversal().started;
    const float press  = g == Stand ? 0.0f : g == Walk ? 1.6f : g == Jog ? 2.4f : 3.6f;
    bool        pressed = false;
    float       since   = -1.0f;
    for (float t = 0.0f; t < 8.0f; t += kDt) {
        PlayerControls in;
        if (g != Stand) in = Move(1.0f);
        in.walk   = g == Walk;
        in.sprint = g == Sprint;
        if (!pressed && (g == Stand ? t > 0.25f : kFace - c.Position().z <= press)) in.jump = pressed = true;
        sim.Step(in, kDt);
        if (c.Traversal().started > before && c.Traversal().active) since = since < 0.0f ? 0.0f : since + kDt;
        if (since >= at) return true;
        if (since >= 0.0f && !c.Traversal().active) return false;
    }
    return false;
}

// Shot, killed or shoved part of the way up: the move stops there and the body goes to the
// physics (it falls back, or slumps over the edge), never into the obstacle; someone still alive
// gets up again and can climb as before.
enum Interrupt { Wound, Kill, Shove };
struct InterruptCase {
    const char* name;
    const char* lane;
    Gait        gait;
    float       at;      // s into the move
    Interrupt   what;
    glm::vec3   dir;     // of the hit: +Z into the face, -Z out of it
    float       height;  // the lane's top
};

void TraverseInterrupt(Simulation& sim, Report& r) {
    r.quiet = true;
    const InterruptCase cases[] = {
        {"climb 2 m, shot from above at the edge", "climb2", Stand, 0.7f, Wound, {0.0f, 0.0f, -1.0f}, 2.0f},
        {"climb 2 m, shot in the back, dies", "climb2", Stand, 0.7f, Kill, {0.0f, 0.0f, 1.0f}, 2.0f},
        {"climb 2.9 m, shot near the top", "climb2_9", Stand, 1.1f, Wound, {0.0f, 0.0f, -1.0f}, 2.9f},
        {"mantle 1 m at a jog, shoved off", "mantle1", Jog, 0.3f, Shove, {0.0f, 0.0f, -1.0f}, 1.0f},
        {"mantle 1.5 m, shoved sideways", "mantle1_5", Stand, 0.6f, Shove, {1.0f, 0.0f, 0.0f}, 1.5f},
        {"hurdle 1 m at a jog, dies over the wall", "hurdle1", Jog, 0.3f, Kill, {-1.0f, 0.0f, 0.0f}, 0.0f},
    };
    for (const InterruptCase& k : cases) {
        r.prefix = k.name;
        Character& c = sim.Player();
        if (!RunUpTo(sim, k.lane, k.gait, k.at)) {
            r.True("move under way when hit", false);
            r.Summary(("never got that far: " + c.Traversal().why).c_str());
            continue;
        }
        const std::vector<const LevelBox*> boxes = LaneBoxes(sim, c.Position().x);
        const glm::vec3 at = c.Position();
        if (k.what == Shove) {
            c.Push(Ragdoll::Torso, k.dir * 45.0f, c.ChestWorld());
        } else {
            HitInfo h;
            h.part    = Ragdoll::Torso;
            h.point   = c.ChestWorld();
            h.dir     = k.dir;
            h.impulse = 8.0f;
            h.damage  = k.what == Kill ? 500.0f : 20.0f;
            h.bullet  = true;
            c.OnHit(h);
        }
        const bool stopped  = !c.Traversal().active;
        const bool physical = c.State() == BodyState::Ragdoll || c.State() == BodyState::Dead;
        float      inside = 0.0f, fastest = 0.0f, lowest = 10.0f, standAt = -1.0f;
        int        nan = 0;
        bool       wasDown = true;
        for (float t = 0.0f; t < 9.0f; t += kDt) {
            sim.Step(PlayerControls{}, kDt);
            for (const auto& gl : c.Globals()) nan += std::isfinite(gl.pos.x + gl.pos.y + gl.pos.z + gl.rot.w) ? 0 : 1;
            const Ragdoll& rd = c.GetRagdoll();
            if (rd.Simulated()) {
                fastest = std::max(fastest, rd.MaxSpeed());
                for (int p = 0; p < Ragdoll::PartCount; ++p) {
                    glm::vec3 w = rd.PartPose(p).pos;
                    lowest      = std::min(lowest, w.y);
                    for (const LevelBox* b : boxes) inside = std::max(inside, DepthIn(*b, w, 0.0f));
                }
            }
            bool down = c.State() == BodyState::Ragdoll || c.State() == BodyState::Dead || c.State() == BodyState::GetUp;
            if (wasDown && !down && standAt < 0.0f) standAt = t;
            wasDown = down;
        }
        r.True("move stopped at the hit", stopped);
        r.True("body went physical", physical);
        r.Max("deepest body part inside the obstacle", inside, 0.02f, "m");
        r.Max("peak body speed", fastest, 15.0f, "m/s");
        r.Min("lowest body part above the floor", lowest, -0.02f, "m");
        r.True("no NaN in pose", nan == 0);
        const glm::vec3 rest = c.Position(), pelvis = c.GetRagdoll().PartPose(Ragdoll::Pelvis).pos;
        char line[400];
        if (k.what == Kill) {
            r.True("dead", c.State() == BodyState::Dead);
            r.Max("came to rest", c.GetRagdoll().MaxSpeed(), 0.5f, "m/s");
            std::snprintf(line, sizeof line, "hit at y %.2f | pelvis at rest x %+.2f y %.2f z %.2f | in %.3f | peak %.1f m/s", at.y, pelvis.x - at.x, pelvis.y,
                          pelvis.z, inside, fastest);
            r.Summary(line);
            sim.Reset();
            continue;
        }
        r.True("back on its feet", standAt >= 0.0f && c.State() == BodyState::Locomotion);
        r.True("standing on something", c.Mover().Grounded());
        const float onFloor = std::abs(rest.y), onTop = std::abs(rest.y - k.height);
        r.Max("feet on the floor or on the top", std::min(onFloor, onTop), 0.06f, "m");
        // Nothing left over from the move: the same lane again, from the standing mark.
        sim.TeleportPlayerTo(std::string("trav_") + k.lane + "_near");
        Run(sim, 0.6f, nullptr);
        const int before = c.Traversal().started;
        Run(sim, 5.0f, [](float t) {
            PlayerControls in;
            in.jump = Once(t, 0.25f);
            return in;
        });
        r.True("climbs again afterwards", c.Traversal().started > before && !c.Traversal().active);
        r.Near("and gets up there", c.Position().y, k.height, 0.06f, "m");
        std::snprintf(line, sizeof line, "hit at y %.2f | up after %.2fs, %s, y %.2f | in %.3f | peak %.1f m/s | again: y %.2f (%s)", at.y, standAt,
                      rest.y > k.height * 0.5f ? "on top" : "on the floor", rest.y, inside, fastest, c.Position().y, c.Traversal().why.c_str());
        r.Summary(line);
    }
    r.prefix.clear();
}

// Up two steps one after the other: onto the 0.75 m step, a few paces, then onto the block behind
// it (another 0.75 m). The second move has to be found from the first's top.
void TraverseChain(Simulation& sim, Report& r) {
    r.quiet = true;
    const float secondFace = kFace + 1.6f;
    for (Gait g : {Stand, Walk, Jog}) {
        r.prefix = std::string("steps twice ") + GaitName(g);
        Character& c = sim.Player();
        sim.TeleportPlayerTo(g == Stand ? "trav_steps_near" : "trav_steps");
        Run(sim, 0.6f, nullptr);
        const int before = c.Traversal().started;
        const float press1 = g == Stand ? 0.0f : g == Walk ? 1.6f : 2.4f;
        const float press2 = g == Jog ? 1.3f : 0.9f;  // the second from closer: there are only 1.6 m of top
        int         presses = 0;
        bool        was = false;
        int         ends = 0;
        TraverseStatus first, second;
        float       endY = 0.0f;
        for (float t = 0.0f; t < 10.0f; t += kDt) {
            PlayerControls in;
            const bool active = c.Traversal().active;
            // Standing: still for the first, then a walk to the second. Moving: forward all the way.
            if (g != Stand || ends >= 1) in = Move(1.0f);
            in.walk = g == Walk || (g == Stand && ends >= 1);
            if (ends >= 2) in = PlayerControls{};
            if (presses == 0 && (g == Stand ? t > 0.25f : kFace - c.Position().z <= press1)) in.jump = true, presses = 1;
            if (presses == 1 && ends == 1 && !active && secondFace - c.Position().z <= press2) in.jump = true, presses = 2;
            sim.Step(in, kDt);
            const TraverseStatus& st = c.Traversal();
            if (st.active && !was) (st.started - before == 1 ? first : second) = st;
            if (was && !st.active) {
                ++ends;
                endY = c.Position().y;
            }
            was = st.active;
            if (ends >= 2 && t > 0.0f && c.State() == BodyState::Locomotion && c.Mover().Grounded()) {
                Run(sim, 1.0f, nullptr);
                break;
            }
        }
        r.Near("moves started", static_cast<float>(c.Traversal().started - before), 2.0f, 0.0f);
        r.True("first is a mantle", first.slot.size() && first.kind == TraverseKind::Mantle);
        r.Near("first probed height", first.height, 0.75f, 0.03f, "m");
        r.True("second is a mantle", second.slot.size() && second.kind == TraverseKind::Mantle);
        r.Near("second probed height", second.height, 0.75f, 0.03f, "m");
        r.Near("ends on the block", endY, 1.5f, 0.06f, "m");
        r.Near("a second later", c.Position().y, 1.5f, 0.06f, "m");
        r.True("on its feet", c.State() == BodyState::Locomotion && c.Mover().Grounded());
        char line[300];
        std::snprintf(line, sizeof line, "1st %s h %.2f d %.2f | 2nd %s h %.2f d %.2f | end y %.3f | why %s", first.slot.c_str(), first.height, first.dist, second.slot.c_str(), second.height,
                      second.dist, c.Position().y, c.Traversal().why.c_str());
        r.Summary(line);
    }
    r.prefix.clear();
}

// Out of a climb or a vault with the stick let go as it started: walking it off and stopping, the
// feet only go forwards, stay put once planted, and are not snatched about. (Seen by eye at the
// end of the 1 m ledge and the wall: a foot flung ahead and drawn back.)
void TraverseExitFeet(Simulation& sim, Report& r) {
    r.quiet = true;
    const char* lanes[] = {"mantle1", "mantle1_5", "climb2_5", "hurdle1"};
    for (const char* lane : lanes) {
        for (Gait g : {Stand, Walk, Jog}) {
            r.prefix = std::string(lane) + " " + GaitName(g) + " let go";
            sim.Reset();
            if (!RunUpTo(sim, lane, g, 0.0f)) {
                r.True("move started", false);
                continue;
            }
            Character&  c = sim.Player();
            const auto& m = c.Skel().Map();
            glm::vec3   p1[2], p2[2];
            float       back[2] = {0.0f, 0.0f}, worst = 0.0f, slide = 0.0f, acc = 0.0f, since = -1.0f;
            int         n = 0;
            char        accAt[96] = "";  // the worst: which foot, when, in what
            for (float t = 0.0f; t < 6.0f && since < 1.5f; t += kDt) {
                sim.Step(PlayerControls{}, kDt);
                if (!c.Traversal().active) since = since < 0.0f ? 0.0f : since + kDt;
                for (int s = 0; s < 2; ++s) {
                    const glm::vec3 p = c.BoneWorld(m.foot[s]).pos;
                    // Measured once the move is over (the clip's own last strides are its own).
                    if (since >= 0.0f && n >= 2) {
                        const float along = glm::dot(p - p1[s], c.Forward());
                        back[s]           = along < -0.002f ? back[s] - along : 0.0f;
                        worst             = std::max(worst, back[s]);
                        const float a     = glm::length(p - 2.0f * p1[s] + p2[s]) / (kDt * kDt);
                        if (a > acc) {
                            acc = a;
                            std::snprintf(accAt, sizeof accAt, "%s %.2fs after, %s", s ? "right" : "left", since, c.Debug().clipName.c_str());
                        }
                        if (c.Debug().contact[s] > 0.5f && since > 0.0f) slide += glm::length(Flatten(p - p1[s]));
                    }
                    p2[s] = p1[s];
                    p1[s] = p;
                }
                ++n;
            }
            // (Matched, the walk-off ends in one of Epic's stops, which bring the lead foot back under
            // the body as it settles: up to 0.44 m as recorded, match_feet measures it.)
            r.Max("a foot drawn back", worst, c.tuning.motionMatching ? 0.55f : 0.10f, "m");
            r.Max("planted feet slid", slide, 0.10f, "m");
            r.Max("ankle acceleration", acc, 200.0f, "m/s2");
            char line[240];
            std::snprintf(line, sizeof line, "back %.3f m | slide %.3f m | ankle %.0f m/s2 (%s)", worst, slide, acc, accAt);
            r.Summary(line);
        }
    }
    r.prefix.clear();
}

// The walls round the map, and the bridge's parapets with nothing behind them: no climbing out.
void TraverseBounds(Simulation& sim, Report& r) {
    r.quiet = true;
    struct Spot {
        const char* name;
        glm::vec3   start;
        float       yaw;   // facing the wall
        float       face;  // m from the start to the wall's face
    };
    const float     kHalfPi = 1.5707963f, ox = kProvingGroundX;
    const Spot spots[] = {
        {"gym west wall", {-39.6f, 0.0f, -36.0f}, -kHalfPi, 6.0f},
        {"gym south wall", {10.0f, 0.0f, -39.6f}, 2.0f * kHalfPi, 6.0f},
        {"gym north wall", {30.0f, 0.0f, 39.6f}, 0.0f, 6.0f},
        {"gym east wall", {39.6f, 0.0f, 25.0f}, kHalfPi, 6.0f},
        {"bridge parapet", {48.0f, 0.0f, 2.0f}, 0.0f, 6.0f},
        {"proving ground east wall", {ox + 193.6f, 0.0f, 100.0f}, kHalfPi, 6.0f},
        {"proving ground north wall", {ox + 20.0f, 0.0f, 213.6f}, 0.0f, 6.0f},
        {"proving ground west wall", {ox + 6.4f, 0.0f, 60.0f}, -kHalfPi, 6.0f},
    };
    for (const Spot& s : spots) {
        for (Gait g : {Stand, Jog, Sprint}) {
            r.prefix = std::string(s.name) + " " + GaitName(g);
            sim.Reset();  // whatever the last run left (over the wall and falling, say); a new player
            Character&      c   = sim.Player();
            const glm::vec3 fwd = DirFromYaw(s.yaw);
            const glm::vec3 p0  = g == Stand ? s.start + fwd * (s.face - 0.7f) : s.start;
            sim.TeleportPlayer(p0, s.yaw);
            Run(sim, 0.6f, nullptr);
            const int   before = c.Traversal().started;
            const float press  = g == Jog ? 2.4f : 3.6f;
            bool        pressed = false;
            float       lowest = 10.0f, furthest = -10.0f;
            std::string seen, trail;  // trail: every change of state, printed if it went wrong
            BodyState   was = c.State();
            for (float t = 0.0f; t < 5.0f; t += kDt) {
                PlayerControls in;
                if (g != Stand) in = Move(1.0f);
                in.sprint = g == Sprint;
                float toFace = s.face - glm::dot(c.Position() - s.start, fwd);
                if (!pressed && (g == Stand ? t > 0.25f : toFace <= press)) in.jump = pressed = true;
                sim.Step(in, kDt);
                float past = glm::dot(c.Position() - s.start, fwd) - s.face;
                if (c.State() != was) {
                    char buf[96];
                    std::snprintf(buf, sizeof buf, " > %s %.2fs y %.2f past %.2f", ToString(c.State()), t, c.Position().y, past);
                    trail += buf;
                    was = c.State();
                }
                if ((c.Position().y < lowest || past > furthest) && (c.Position().y < -0.05f || past > 0.0f)) {
                    char buf[160];
                    std::snprintf(buf, sizeof buf, " | t %.2f %s y %.2f past %.2f", t, ToString(c.State()), c.Position().y, past);
                    seen = buf;
                }
                lowest   = std::min(lowest, c.Position().y);
                furthest = std::max(furthest, past);
            }
            r.True("no climb or vault", c.Traversal().started == before);
            r.Max("never past the face", furthest, 0.0f, "m");
            r.Min("never below the floor", lowest, -0.05f, "m");
            r.Summary((std::string(c.Traversal().started == before ? "refused: " : "STARTED: ") + c.Traversal().why + seen).c_str());
            if (furthest > 0.0f || lowest < -0.05f) r.Summary(("states:" + trail).c_str());
        }
    }
    r.prefix.clear();
}

struct Outcome {
    bool           started = false, finished = false, jumped = false;
    TraverseStatus st;
    float          handErr = 0.0f, handTicks = 0.0f;
    float          bodyIn = 0.0f, bodyInT = 0.0f;
    std::string    bodyInPart;
    float          headVy = 0.0f, time = 0.0f;
    glm::vec3      end{0.0f}, later{0.0f};
    BodyState      endState = BodyState::Locomotion, laterState = BodyState::Locomotion;
    bool           laterGrounded = false;
    Recorder       rec;
    float          ownAccel = 0.0f;  // the move's clip on its own, at the pace it was played: pose accel p99
    float          ownHeadVy = 0.0f; // and the fastest its head goes up or down
};

// The fastest the head goes up or down in a clip on its own, played at `rate`.
float ClipHeadVy(const Clip& c, const Skeleton& sk, float rate) {
    Pose               pose;
    std::vector<Xform> g;
    float              most = 0.0f, prev = 0.0f;
    const float        dt   = 1.0f / 60.0f;
    for (float t = 0.0f; t <= c.duration; t += dt) {
        c.Sample(t, pose, sk);
        ComputeGlobals(sk, pose, g);
        const float y = g[static_cast<size_t>(sk.Map().head)].pos.y + c.RootAt(t).pos.y;
        if (t > 0.0f) most = std::max(most, std::abs(y - prev) / dt);
        prev = y;
    }
    return most * rate;
}

Outcome RunLane(Simulation& sim, const LaneSpec& L, Gait g) {
    Outcome o;
    const std::string marker = std::string("trav_") + L.lane + (g == Stand ? "_near" : "");
    sim.TeleportPlayerTo(marker);
    Run(sim, 0.6f, nullptr);
    Character&  c     = sim.Player();
    const float laneX = c.Position().x;
    const std::vector<const LevelBox*> boxes = LaneBoxes(sim, laneX);
    const auto& m = c.Skel().Map();
    struct Part {
        int         bone;
        float       r;
        const char* name;
    };
    const Part parts[] = {{m.hips, 0.10f, "hips"},          {m.chest, 0.10f, "chest"},      {m.head, 0.09f, "head"},        {m.lowerArm[0], 0.04f, "elbow_l"},
                          {m.lowerArm[1], 0.04f, "elbow_r"}, {m.hand[0], 0.025f, "hand_l"}, {m.hand[1], 0.025f, "hand_r"},  {m.calf[0], 0.05f, "knee_l"},
                          {m.calf[1], 0.05f, "knee_r"},      {m.foot[0], 0.05f, "ankle_l"}, {m.foot[1], 0.05f, "ankle_r"}, {m.toe[0], 0.015f, "toe_l"},
                          {m.toe[1], 0.015f, "toe_r"}};
    const int   startedBefore = c.Traversal().started;
    const float press         = g == Stand ? 0.0f : g == Walk ? 1.6f : g == Jog ? 2.4f : 3.6f;  // m from the face
    bool        pressed = false, wasActive = false;
    float       prevHead = c.HeadWorld().y, endAt = -1.0f;
    const float limit = 9.0f;
    for (float t = 0.0f; t < limit; t += kDt) {
        PlayerControls in;
        bool           going = g != Stand && endAt < 0.0f && !o.started;
        if (g != Stand && endAt < 0.0f) in = Move(1.0f);  // hold forward until it is over
        in.walk   = g == Walk;
        in.sprint = g == Sprint;
        if (!pressed && (g == Stand ? t > 0.25f : kFace - c.Position().z <= press)) {
            in.jump = true;
            pressed = true;
        }
        (void)going;
        sim.Step(in, kDt);
        const TraverseStatus& st = c.Traversal();
        if (st.started > startedBefore && !o.started) {
            o.started = true;
            o.st      = st;
            if (const Clip* own = sim.Anims().Get(st.slot)) {
                o.ownAccel  = ClipAccel(*own, sim.Skel(), st.rate).Pct(0.99f);
                o.ownHeadVy = ClipHeadVy(*own, sim.Skel(), std::max(st.rate, 1.0f));
                // Over a higher wall than the clip's the drop behind is longer, and a fall's speed
                // goes as the root of its height.
                for (const auto& mv : c.TraverseMoves()) {
                    if (mv.slot == st.slot && st.kind == TraverseKind::Hurdle && mv.info.height > 0.1f)
                        o.ownHeadVy *= std::sqrt(std::max(1.0f, st.height / mv.info.height));
                }
            }
        }
        if (c.State() == BodyState::Air || c.State() == BodyState::JumpStart) o.jumped |= !st.active;
        if (st.active) {
            o.rec.Sample(c);
            o.time += kDt;
            for (int s = 0; s < 2; ++s) {
                if (c.Metrics().handError[s] > 0.0f) {
                    o.handErr = std::max(o.handErr, c.Metrics().handError[s]);
                    o.handTicks += kDt;
                }
            }
            for (const Part& p : parts) {
                if (p.bone < 0) continue;
                glm::vec3 w = c.BoneWorld(p.bone).pos;
                for (const LevelBox* b : boxes) {
                    float d = DepthIn(*b, w, p.r);
                    if (d > o.bodyIn) {
                        o.bodyIn     = d;
                        o.bodyInPart = p.name;
                        o.bodyInT    = o.time;
                    }
                }
            }
            float hy = c.HeadWorld().y;
            o.headVy = std::max(o.headVy, std::abs(hy - prevHead) / kDt);
        }
        prevHead = c.HeadWorld().y;
        if (wasActive && !st.active && endAt < 0.0f) {
            o.finished = true;
            o.end      = c.Position();
            o.endState = c.State();
            endAt      = t;
        }
        wasActive = st.active;
        if (endAt >= 0.0f && t > endAt + 1.0f) break;
        if (!o.started && pressed && t > 4.0f + (g == Stand ? 0.0f : 3.0f)) break;
    }
    o.later         = c.Position();
    o.laterState    = c.State();
    o.laterGrounded = c.Mover().Grounded();
    if (!o.started) o.st = c.Traversal();  // why it did not
    return o;
}

std::string sim_why(const Outcome& o) { return (o.st.why.empty() ? std::string("?") : o.st.why) + (o.st.fit.empty() ? "" : " [" + o.st.fit + "]") + (o.st.fitNear.empty() ? "" : " near: [" + o.st.fitNear + "]"); }

void Check(Report& r, const LaneSpec& L, Gait g, const Outcome& o) {
    r.prefix = std::string(L.lane) + " " + GaitName(g);
    char line[400];
    if (L.expect < 0) {
        r.True("no climb or vault", !o.started);
        std::snprintf(line, sizeof line, "no move (%s)%s", o.st.why.c_str(), o.jumped ? ", jumped" : "");
        r.Summary(line);
        return;
    }
    r.True("started", o.started);
    if (!o.started) {
        r.Summary(("did not start: " + sim_why(o)).c_str());
        return;
    }
    r.True(("move is " + std::string(ToString(static_cast<TraverseKind>(L.expect)))).c_str(), static_cast<int>(o.st.kind) == L.expect);
    r.Near("probed height", o.st.height, L.height, 0.03f, "m");
    r.True("finished", o.finished);
    const bool over = L.expect == kHurdle;
    float      top  = over ? 0.0f : L.height;
    r.Near("end feet height", o.end.y, top, 0.06f, "m");
    // Along the face's normal, from where it went over (the angled lane is not square to +Z).
    const float past = glm::dot(Flatten(o.end - o.st.edge), -o.st.normal);
    r.Min("end past the face", past, over ? L.depth + 0.3f : 0.15f, "m");
    r.True("ends in locomotion", o.endState == BodyState::Locomotion);
    r.Near("a second later, height", o.later.y, top, 0.06f, "m");
    r.True("a second later, on its feet", o.laterGrounded && (o.laterState == BodyState::Locomotion || o.laterState == BodyState::Land));
    if (o.handTicks > 0.0f) r.Max("hands off the edge max", o.handErr, 0.03f, "m");
    r.Max("body inside the obstacle", o.bodyIn, 0.06f, "m");
    // (Or the move's own clip, as recorded and at the pace it was played, and a tenth: a sprint's
    // mantle drives the knee up at over 2900 on its own.)
    r.Max("pose accel p99", o.rec.poseAccel.Pct(0.99f), std::max(3000.0f, 1.1f * o.ownAccel), "rad/s2");
    if (o.rec.poseAccel.Pct(0.99f) > 3000.0f) r.Info("... the clip's own p99", o.ownAccel, "rad/s2");
    // A 10 cm pop in one tick is 6 m/s; a clip whose own jump is faster than that (the pack's
    // 2.95 m climb springs up at 6.4 m/s) may go 10 % past its own.
    r.Max("head vertical speed max", o.headVy, std::max(6.0f, 1.1f * o.ownHeadVy), "m/s");
    if (o.headVy > 6.0f) r.Info("... the clip's own", o.ownHeadVy, "m/s");
    r.True("no NaN in pose", o.rec.nanFrames == 0);
    std::snprintf(line, sizeof line, "%-6s %-20s h %.2f d %.2f off %+.2f x%.2f | hands %.3f (%.2fs) | in %.3f %-7s at %.2fs | end y %+.3f z %+.2f | head %.1f m/s | %.2fs",
                  ToString(o.st.kind), o.st.slot.c_str(), o.st.height, o.st.dist, o.st.residual, o.st.rate, o.handErr, o.handTicks, o.bodyIn, o.bodyInPart.c_str(), o.bodyInT,
                  o.end.y - top, past, o.headVy, o.time);
    r.Summary(line);
}

const LaneSpec kLanes[] = {
    {"mantle0_5", 0.5f, 6.0f, kMantle},   {"mantle0_75", 0.75f, 6.0f, kMantle}, {"mantle1", 1.0f, 6.0f, kMantle},   {"mantle1_25", 1.25f, 6.0f, kMantle},
    {"mantle1_5", 1.5f, 6.0f, kMantle},   {"climb1_75", 1.75f, 6.0f, kClimb},   {"climb2", 2.0f, 6.0f, kClimb},     {"climb2_5", 2.5f, 6.0f, kClimb},
    {"climb2_9", 2.9f, 6.0f, kClimb},     {"hurdle0_6", 0.6f, 0.25f, kHurdle},  {"hurdle0_9", 0.9f, 0.25f, kHurdle}, {"hurdle1", 1.0f, 0.25f, kHurdle},
    {"hurdle1_2", 1.2f, 0.25f, kHurdle},  {"hurdle_thick", 1.0f, 0.5f, kHurdle}, {"angled", 1.0f, 6.0f, kMantle},  {"steps", 0.75f, 1.6f, kMantle},
    {"toohigh", 3.4f, 6.0f, -1},          {"ceiling", 1.0f, 6.0f, -1},
};

void TraverseMatrix(Simulation& sim, Report& r) {
    r.quiet = true;
    r.Info("moves read off the clips", static_cast<float>(sim.Player().TraverseMoves().size()));
    // Every trav_ clip the set gives is read as a move (a set with fewer of them than Epic's 18 is
    // fine; one that gives a clip and cannot use it is not), and each kind has one.
    for (const auto& [slot, why] : sim.Player().TraverseRejects()) std::printf("##   not usable: %-22s %s%c", slot.c_str(), why.c_str(), 10);
    r.Near("trav_ clips in the set that cannot be used", static_cast<float>(sim.Player().TraverseRejects().size()), 0.0f, 0.0f);
    for (TraverseKind kind : {TraverseKind::Mantle, TraverseKind::Climb, TraverseKind::Hurdle}) {
        int n = 0;
        for (const auto& mv : sim.Player().TraverseMoves()) n += mv.info.kind == kind ? 1 : 0;
        r.Min((std::string("moves to ") + ToString(kind)).c_str(), static_cast<float>(n), 1.0f);
    }
    // LOCO_TRAV_LANES=climb2_9,hurdle1 runs only those lanes (to look at one closely).
    const char* only = std::getenv("LOCO_TRAV_LANES");
    for (const LaneSpec& L : kLanes) {
        if (only && *only) {
            bool listed = false;
            for (const char* p = only; *p;) {
                const char* e = std::strchr(p, ',');
                size_t      n = e ? static_cast<size_t>(e - p) : std::strlen(p);
                listed |= std::string(p, n) == L.lane;
                p += n + (e ? 1 : 0);
            }
            if (!listed) continue;
        }
        for (Gait g : {Stand, Walk, Jog, Sprint}) {
            Outcome  o    = RunLane(sim, L, g);
            LaneSpec spec = L;
            // Sprinting at the first step, a 1.5 m wall 1.6 m behind it: every mantle that suits
            // the speed would run into the wall, so it is a plain jump.
            if (std::string(L.lane) == "steps" && g == Sprint) spec.expect = -1;
            Check(r, spec, g, o);
        }
    }
    r.prefix.clear();
}

// Carrying a crate in both hands: jump does nothing in front of a ledge.
void TraverseCarrying(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("trav_mantle1_near");
    Run(sim, 0.4f, nullptr);
    Character& c = sim.Player();
    glm::vec3  p = c.Position() + glm::vec3(0.0f, 0.18f, 0.45f) + glm::vec3(0.6f, 0.0f, -0.2f);
    sim.AddProp(PropLibrary::Crate(), {p, kQuatIdentity});
    Run(sim, 0.5f, nullptr);
    // Face the crate, pick it up, turn back to the ledge.
    Run(sim, 2.5f, [&](float t) {
        PlayerControls in;
        in.interact = Once(t, 0.0f);
        return in;
    });
    r.True("holding the crate", c.TwoHandItem() >= 0);
    sim.TeleportPlayerTo("trav_mantle1_near");
    int before = c.Traversal().started;
    Run(sim, 2.0f, [&](float t) {
        PlayerControls in;
        in.jump = Once(t, 0.2f);
        return in;
    });
    r.True("no climb while carrying", c.Traversal().started == before);
    r.True("still holding the crate", c.TwoHandItem() >= 0);
}

// The nearest station label to a point (what the edge is part of), for the listing.
std::string NearLabel(Simulation& sim, const glm::vec3& p) {
    const LevelLabel* best = nullptr;
    float             d    = 1e9f;
    for (const LevelLabel& l : sim.GetLevel().labels) {
        const float dl = glm::distance(Flatten(l.pos), Flatten(p));
        if (dl < d) d = dl, best = &l;
    }
    return best ? best->text.substr(0, 40) : std::string("?");
}

// Every edge the survey marks as climbable (the bands on the level) is climbed in play, from a
// standing start where the survey's probe stood, with the move it was marked for; each edge of
// the CLIMB EDGES station (Level.cpp section 15) and every fourth elsewhere. Its three shapes
// that cannot be climbed carry no band, and a jump at them starts no move.
void ClimbEdges(Simulation& sim, Report& r) {
    r.quiet                          = true;
    const std::vector<ClimbEdge>& es = sim.ClimbEdges();
    const auto inStation = [](const glm::vec3& p) { return p.x > 30.0f && p.x < 44.5f && p.z > 10.5f && p.z < 26.5f; };
    int        counts[3] = {0, 0, 0}, station = 0;
    for (size_t i = 0; i < es.size(); ++i) {
        const ClimbEdge& e = es[i];
        if (e.kind >= 0 && e.kind < 3) ++counts[e.kind];
        const glm::vec3 m = 0.5f * (e.a + e.b);
        station += inStation(m) ? 1 : 0;
        char line[220];
        std::snprintf(line, sizeof(line), "edge %3zu %-6s %.2f m, %.1f m long at (%.1f, %.1f) facing %+.0f deg | %s", i, ClimbKindName(e.kind), e.height, glm::distance(e.a, e.b), m.x,
                      m.z, Degrees(YawOf(e.normal)), NearLabel(sim, m).c_str());
        r.Summary(line);
    }
    r.Info("edges marked: mantle", static_cast<float>(counts[static_cast<int>(TraverseKind::Mantle)]));
    r.Info("edges marked: climb", static_cast<float>(counts[static_cast<int>(TraverseKind::Climb)]));
    r.Info("edges marked: vault", static_cast<float>(counts[static_cast<int>(TraverseKind::Hurdle)]));
    r.Min("edges marked in the CLIMB EDGES station", static_cast<float>(station), 20.0f);
    r.Min("edges marked elsewhere in the level", static_cast<float>(es.size() - static_cast<size_t>(station)), 20.0f);
    // A band for each edge, on the level, except in the places made to look real (the apartment,
    // the night yard): there the edges are found all the same, unmarked.
    int bands = 0, bandsInPlaces = 0, marked = 0;
    for (const LevelBox& b : sim.GetLevel().boxes) {
        if (b.collide || b.half.y >= 0.04f || b.half.z >= 0.005f) continue;
        const LevelZone* z = sim.GetLevel().ZoneAt(b.center);
        (z && !z->bands ? bandsInPlaces : bands) += 1;
    }
    int unmarked = 0;
    for (const ClimbEdge& e : es) {
        const LevelZone* z = sim.GetLevel().ZoneAt((e.a + e.b) * 0.5f);
        (z && !z->bands ? unmarked : marked) += 1;
    }
    r.Min("a band on the level for each edge", static_cast<float>(bands), static_cast<float>(marked));
    r.Max("bands in the apartment and the night yard", static_cast<float>(bandsInPlaces), 0.0f);
    r.Info("edges found there, unmarked", static_cast<float>(unmarked));

    // The station's three that are not to be climbed: no band on them.
    const glm::vec3 notClimbable[3] = {{33.0f, 1.7f, 24.5f}, {37.5f, 0.6f, 24.5f}, {42.0f, 0.75f, 24.625f}};
    const char*     notNames[3]     = {"3.4 m block", "block under the roof", "narrow ledge"};
    for (int k = 0; k < 3; ++k) {
        int marked = 0;
        for (const ClimbEdge& e : es) {
            const LevelBox& b = sim.GetLevel().boxes[static_cast<size_t>(e.box)];
            marked += glm::distance(b.center, notClimbable[k]) < 0.05f ? 1 : 0;
        }
        r.prefix = notNames[k];
        r.Max("edges marked on it", static_cast<float>(marked), 0.0f);
        // And in play: a jump at it, from in front, starts no move.
        sim.Reset();
        const glm::vec3 front = glm::vec3(notClimbable[k].x, 0.0f, k == 2 ? 23.6f : 22.9f);
        sim.TeleportPlayer(front, 0.0f);
        Run(sim, 0.5f, nullptr);
        const int before = sim.Player().Traversal().started;
        Run(sim, 2.5f, [&](float t) {
            PlayerControls in;
            in.jump = Once(t, 0.25f);
            return in;
        });
        r.True("a jump at it starts no climb", sim.Player().Traversal().started == before);
    }

    // Jogged up onto a short top, the stick let go once the move starts: it stops on the top, as
    // anyone would, not carried off the far side by the stride the clip ends in (the 1.4 m wall,
    // 1 m deep: face at z 12, back at z 13).
    {
        r.prefix = "jogged onto the 1 m deep wall, stick let go";
        sim.Reset();
        sim.TeleportPlayer({40.0f, 0.0f, 8.6f}, 0.0f);
        Run(sim, 0.5f, nullptr);
        Character& c       = sim.Player();
        const int  before  = c.Traversal().started;
        bool       pressed = false;
        Run(sim, 5.0f, [&](float) {
            PlayerControls in;
            const bool     started = c.Traversal().started > before;
            if (!started) in.move = {0.0f, 1.0f};
            if (!pressed && !started && 12.0f - c.Position().z <= 2.4f) in.jump = pressed = true;
            return in;
        });
        r.True("a move started", c.Traversal().started > before);
        r.Near("on top at the end (feet)", c.Position().y, 1.4f, 0.1f, "m");
        r.Max("... short of its far side (z)", c.Position().z, 12.95f, "m");
    }

    // A stand of steps (the validation lab's spheres, 0.45, 0.80 and 1.15 m, 0.55 m deep each):
    // from the floor in front, or from its first step, the move is onto the step ahead or none,
    // never past it onto the next (the run-up would run into the step between).
    for (int from = 0; from < 2; ++from) {
        const glm::vec3 feet(kPbrLabX + 2.7f, from ? 0.45f : 0.0f, kPbrLabZ - (from ? 0.55f : 1.5f));
        const float     ahead = kPbrLabZ + (from ? -0.275f : -0.825f);  // the face of the step ahead
        glm::vec3       face{0.0f};
        std::string     why;
        const int       k = Character::ProbeEdge(sim.Physics(), feet, glm::vec3(0.0f, 0.0f, 1.0f), nullptr, &face, &why);
        r.prefix          = from ? "stand of steps, from its first" : "stand of steps, from the floor";
        r.Max("a move planned past the step ahead", k >= 0 ? face.z - ahead : 0.0f, 0.05f, "m");
    }

    // Climbed in play.
    // Every one in the station and in the two places (furniture, containers: each is its own
    // case); one in four elsewhere in the gym.
    int tried = 0, climbed = 0, elsewhere = 0;
    for (size_t i = 0; i < es.size(); ++i) {
        const ClimbEdge&  e     = es[i];
        const glm::vec3   m     = 0.5f * (e.a + e.b);
        const bool        st    = inStation(m);
        const LevelZone*  zone  = sim.GetLevel().ZoneAt(m);
        const bool        place = zone && !zone->bands;
        if (!st && !place && (elsewhere++ % 4) != 0) continue;
        char label[96];
        std::snprintf(label, sizeof(label), "edge %zu %s %.2f m (%.1f, %.1f)", i, ClimbKindName(e.kind), e.height, m.x, m.z);
        r.prefix = label;
        sim.Reset();
        Character& c = sim.Player();
        // Where the probe stood, moved along to the middle of the segment.
        const glm::vec3 along = SafeNormalize(e.b - e.a, glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::vec3 feet  = e.stand + along * glm::dot(m - e.stand, along);
        sim.TeleportPlayer(feet, YawOf(-e.normal));
        Run(sim, 0.6f, nullptr);
        const int before = c.Traversal().started;
        bool      started = false, finished = false, wasActive = false;
        int       kind    = -1;
        glm::vec3 end{0.0f};
        for (float t = 0.0f; t < 7.0f; t += kDt) {
            PlayerControls in;
            in.jump = Once(t, 0.25f);
            sim.Step(in, kDt);
            const TraverseStatus& ts = c.Traversal();
            if (ts.started > before && ts.active && !started) {
                started = true;
                kind    = static_cast<int>(ts.kind);
            }
            if (wasActive && !ts.active) {
                finished = true;
                Run(sim, 0.8f, nullptr);
                end = c.Position();
                break;
            }
            wasActive = ts.active;
        }
        ++tried;
        const float past = glm::dot(end - m, -e.normal);  // how far beyond the face it ended
        r.True("the jump starts a move", started);
        if (started) r.True((std::string("... the one it is marked for: ") + ClimbKindName(e.kind)).c_str(), kind == e.kind);
        r.True("... and it is completed", finished);
        if (finished) {
            if (e.kind == static_cast<int>(TraverseKind::Hurdle)) {
                r.Min("over it: past the face", past, 0.3f, "m");
                // On what is behind, which need not be the floor in front: over a sofa's back
                // a vault may come down on its seat (0.44 m) or carry on past it to the floor.
                RayHit      g;
                const float under = sim.Physics().Raycast(end + kUp * 0.5f, end - kUp * 1.0f, g, Layer::Static) ? g.point.y : -1e3f;
                r.Near("on what is behind it (feet on the solid under them)", end.y, under, 0.15f, "m");
                r.Max("... below its top", end.y - m.y, -0.25f, "m");
            } else {
                r.Min("on top: past the face", past, 0.15f, "m");
                // The solid floor under it, not the body: on stairs the body rides the invisible
                // ramp through the step edges (the feet are on the treads).
                RayHit      g;
                const float floor = sim.Physics().Raycast(end + kUp * 0.5f, end - kUp * 1.0f, g, Layer::Static) ? g.point.y : end.y;
                r.Near("on top (the floor under it at the top's height)", floor, m.y, 0.12f, "m");
            }
        }
        const bool ok = started && finished && kind == e.kind;
        climbed += ok ? 1 : 0;
        if (!ok) {
            char why[200];
            std::snprintf(why, sizeof(why), "not climbed: started %d (%s) finished %d | %s", started ? 1 : 0, started ? ClimbKindName(kind) : "-", finished ? 1 : 0,
                          c.Traversal().why.c_str());
            r.Summary(why);
        }
    }
    r.prefix.clear();
    r.Info("edges tried in play", static_cast<float>(tried));
    r.Near("edges tried that were climbed as marked", static_cast<float>(climbed), static_cast<float>(tried), 0.0f);
}

// Pressed against a wall and standing still (walked into it, then let go): the body stays where
// it is, and a jump there climbs the wall as a jump from a step back does.
void TraverseGlued(Simulation& sim, Report& r) {
    const std::vector<ClimbEdge>& es = sim.ClimbEdges();
    int tried = 0;
    // One edge of each kind and height in the station, each met square on and at 35 degrees to
    // either side (nobody walks into a wall square on).
    std::vector<int> seen;
    for (size_t i = 0; i < es.size(); ++i) {
        const ClimbEdge& e = es[i];
        const glm::vec3  m = 0.5f * (e.a + e.b);
        if (!(m.x > 30.0f && m.x < 44.5f && m.z > 10.5f && m.z < 26.5f)) continue;  // the CLIMB EDGES station
        if (glm::distance(e.a, e.b) < 1.6f) continue;
        const int key = e.kind * 100 + static_cast<int>(std::round(e.height * 10.0f));
        if (std::find(seen.begin(), seen.end(), key) != seen.end()) continue;
        seen.push_back(key);
      for (int side = -1; side <= 1; ++side) {
        ++tried;
        char label[96];
        std::snprintf(label, sizeof(label), "edge %zu %s %.2f m, %s", i, ClimbKindName(e.kind), e.height, side == 0 ? "square on" : side < 0 ? "from the left" : "from the right");
        r.prefix = label;
        sim.Reset();
        Character&      c     = sim.Player();
        const glm::vec3 along = SafeNormalize(e.b - e.a, glm::vec3(1.0f, 0.0f, 0.0f));
        // Met at an angle the body slides along the face the way it faces, so it starts towards
        // the other end (from the middle, a quick start slid 2.3 m, off the end of a 4 m face).
        const float yaw   = YawOf(-e.normal) + Radians(35.0f) * static_cast<float>(side);
        const float back  = side != 0 ? std::max(0.0f, 0.5f * glm::distance(e.a, e.b) - 0.6f) : 0.0f;
        const float shift = glm::dot(DirFromYaw(yaw), along) > 0.0f ? -back : back;
        sim.TeleportPlayer(e.stand + along * (glm::dot(m - e.stand, along) + shift), yaw);
        Run(sim, 0.4f, nullptr);
        // Into the wall, then hands off.
        // (Not for long: met at an angle the body slides along the wall, and off its end.)
        Run(sim, 0.9f, [](float) {
            PlayerControls in;
            in.move = {0.0f, 1.0f};
            return in;
        });
        float drift = 0.0f, fastest = 0.0f;
        glm::vec3 from = c.Position();
        Run(sim, 1.0f, nullptr);
        from = c.Position();
        Run(sim, 2.0f, nullptr, nullptr, [&](float) { fastest = std::max(fastest, glm::length(Flatten(c.Velocity()))); });
        drift = glm::length(Flatten(c.Position() - from));
        // (Met at an angle the body may have slid off the end of a short face, or round a block
        // that stands askew: then it is not against this face, and there is nothing to ask.)
        const float out = glm::dot(c.Position() - m, e.normal), aside = std::abs(glm::dot(c.Position() - m, along));
        if (side != 0 && (out < 0.2f || aside > 0.5f * glm::distance(e.a, e.b) - 0.35f)) {
            r.Info("slid off this face: not asked", aside, "m");
            --tried;
            continue;
        }
        r.Max("to the face (feet)", out, 0.5f, "m");
        r.Max("standing still: speed (most)", fastest, 0.05f, "m/s");
        r.Max("standing still: moved in 2 s", drift, 0.03f, "m");
        r.Info("facing the wall (1: square on)", glm::dot(c.Forward(), -e.normal));
        const int before = c.Traversal().started;
        bool      started = false, finished = false, wasActive = false;
        glm::vec3 end{0.0f};
        for (float t = 0.0f; t < 7.0f; t += kDt) {
            PlayerControls in;
            in.jump = Once(t, 0.25f);
            sim.Step(in, kDt);
            const TraverseStatus& ts = c.Traversal();
            started = started || (ts.started > before && ts.active);
            if (wasActive && !ts.active) {
                finished = true;
                Run(sim, 0.8f, nullptr);
                end = c.Position();
                break;
            }
            wasActive = ts.active;
        }
        r.True("the jump starts a move", started);
        if (!started) r.Summary((std::string(label) + ": not started | " + c.Traversal().why).c_str());
        r.True("... and it is completed", finished);
        if (finished && e.kind != static_cast<int>(TraverseKind::Hurdle)) r.Near("on top (feet)", end.y, m.y, 0.15f, "m");
      }
    }
    r.prefix.clear();
    r.Min("walls tried", static_cast<float>(tried), 9.0f);
}

// Sprinting along a wall, a few degrees into it: the body slides along at the sprint, and never
// stops dead for a tick. (Officers running along the container stopped for a tick every few: the
// mover left them a hair off the wall, under what Bullet's sweep counts as touching, and the next
// move met it at once. From 6 m/s to nothing and back, the gun in the hand jerking the arm about,
// 14000 rad/s2.)
void SprintAlongWall(Simulation& sim, Report& r) {
    int tried = 0;
    // A wall of the level's kind (static, as the container is), 16 m long and 2.6 m high, on the
    // open track, its face half a metre to one side of where the run starts.
    for (int side = -1; side <= 1; side += 2) {
        for (float deg : {3.0f, 8.0f, 15.0f}) {
            for (int armed = 0; armed < 2; ++armed) {
                char label[96];
                std::snprintf(label, sizeof(label), "wall on the %s, %2.0f deg in%s", side < 0 ? "left" : "right", deg, armed ? ", pistol" : "");
                r.prefix = label;
                sim.Reset();
                sim.TeleportPlayerTo("track");
                Run(sim, 0.3f, nullptr);
                Character&      c     = sim.Player();
                const glm::vec3 start = c.Position();
                const glm::vec3 along = SafeNormalize(Flatten(c.Forward()), kFwd);
                const glm::vec3 out   = glm::normalize(glm::cross(along, kUp)) * static_cast<float>(side);  // towards the wall
                if (armed) {
                    // (Picked up off a stand in front of the body, as the matrix scenarios give it.)
                    const int idx = sim.AddProp(PropLibrary::Pistol(), {c.Position() + c.Forward() * 0.55f + kUp * 0.9f, kQuatIdentity});
                    sim.Physics().SetKinematic(sim.Props()[static_cast<size_t>(idx)].body, true);
                    PlayerControls take;
                    take.interact = true;
                    sim.Step(take, kDt);
                    Run(sim, 1.5f, nullptr);
                    r.True("pistol in hand", c.Equipped() == WeaponKind::Pistol);
                }
                ShapeDesc wall;
                wall.type = ShapeDesc::Box;
                wall.half = {0.25f, 1.3f, 8.0f};
                sim.Physics().AddBody(wall, {start + out * 0.75f + along * 7.5f + kUp * 1.3f, FromTo(kFwd, along)}, 0.0f, Layer::Static, Layer::All, {BodyKind::World, -1, -1, true}, 0.9f, 0.05f);
                const glm::vec3 dir = glm::normalize(along * std::cos(Radians(deg)) + out * std::sin(Radians(deg)));
                sim.TeleportPlayer(start, YawOf(dir));
                Run(sim, 0.3f, nullptr);
                const float end = 14.5f;  // m along it: a metre short of its end
                Recorder    rec;
                bool        fast = false;
                int         stalls = 0, ticks = 0;
                float       ran = 0.0f;
                for (float t = 0.0f; t < 4.0f; t += kDt) {
                    PlayerControls in;
                    in.move   = {0.0f, 1.0f};
                    in.sprint = true;
                    sim.Step(in, kDt);
                    rec.Sample(c);
                    const float speed = glm::length(Flatten(c.Velocity()));
                    fast              = fast || speed > 4.5f;
                    if (fast) ++ticks, stalls += speed < 1.5f ? 1 : 0;
                    ran = glm::dot(c.Position() - start, along);
                    if (ran > end) break;
                }
                ++tried;
                r.True("got up to a sprint along it", fast);
                r.Max("ticks stopped dead once at a sprint", static_cast<float>(stalls), 0.0f);
                r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1900.0f, "rad/s2");
                r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
                r.Min("ran along it, sliding (not held at the wall)", ran, 12.0f, "m");
            }
        }
    }
    r.prefix.clear();
    r.Min("runs along walls", static_cast<float>(tried), 12.0f);
}

}  // namespace

std::vector<kit::Scenario> TraverseScenarios() {
    return {
        {"traverse_matrix", TraverseMatrix},
        {"traverse_carrying", TraverseCarrying},
        {"traverse_interrupt", TraverseInterrupt},
        {"traverse_chain", TraverseChain},
        {"traverse_bounds", TraverseBounds},
        {"traverse_exit_feet", TraverseExitFeet},
        {"climb_edges", ClimbEdges},
        {"traverse_glued", TraverseGlued},
        {"sprint_along_wall", SprintAlongWall},
    };
}
