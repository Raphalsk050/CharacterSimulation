// The body and the capsule that moves it (physics/CharacterMover.h). The capsule is what meets
// walls; the body is drawn round the skeleton, and whatever of it reaches past the capsule goes
// into a wall the capsule is against. Measured on the body's physical parts (the hit shapes the
// debug view draws over the mesh, which they follow closely).
//   e2e   capsule_fits_body    standing, walking, running, crouched, aiming: how far the trunk,
//                              head and legs reach past the capsules (the arms apart: a hand may
//                              touch a wall, a weapon has its own way of keeping out of one; and,
//                              on the move, the striding shins and feet: walked into a wall, the
//                              body stops and stands, capsule_wall)
//         capsule_wall         walked into a wall, standing and crouched, aiming or not, and
//                              crouched turning to face one: how far into it the body goes
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "TestKit.h"

using namespace kit;
using namespace loco;

namespace {

bool IsArmPart(int k) { return k == Ragdoll::ForeArmL || k == Ragdoll::ForeArmR || k == Ragdoll::HandL || k == Ragdoll::HandR; }
bool IsLeg(const RagdollPart& part) { return std::strstr(part.name, "thigh") || std::strstr(part.name, "calf") || std::strstr(part.name, "foot"); }
bool IsUpperArm(const RagdollPart& part) { return std::strstr(part.name, "upperarm") != nullptr; }

// The points of a part's shape that reach furthest out flat (a box's corners; a capsule's or a
// sphere's centres, with the radius to add).
template <typename F>
void Support(const RagdollPart& part, const Xform& pose, F&& each) {
    const ShapeDesc& s = part.shape;
    switch (s.type) {
        case ShapeDesc::Box:
            for (int i = 0; i < 8; ++i) each(pose.Apply({(i & 1 ? 1.0f : -1.0f) * s.half.x, (i & 2 ? 1.0f : -1.0f) * s.half.y, (i & 4 ? 1.0f : -1.0f) * s.half.z}), 0.0f);
            break;
        case ShapeDesc::Capsule:
            each(pose.Apply({0.0f, 0.5f * s.height, 0.0f}), s.radius);
            each(pose.Apply({0.0f, -0.5f * s.height, 0.0f}), s.radius);
            break;
        case ShapeDesc::Cylinder:
            for (int i = 0; i < 2; ++i) each(pose.Apply({0.0f, (i ? 1.0f : -1.0f) * s.half.y, 0.0f}), s.half.x);
            break;
        case ShapeDesc::Hull:
            for (const glm::vec3& q : s.points) each(pose.Apply(q), 0.0f);
            break;
        default: each(pose.pos, s.radius); break;
    }
}

struct Reach {
    float body = 0.0f, arms = 0.0f, stride = 0.0f;  // m past the capsules' surface, flat: the trunk and head (and legs, still); the arms; the legs on the move
    float front = 0.0f, back = 0.0f, side = 0.0f;  // m from the axis, along the facing, behind, to the side (trunk, head, legs)
    std::string worst;                             // the part that reached furthest past it
    float       worstFront = 0.0f, worstSide = 0.0f;  // ... where (from the feet)
};

void Measure(Character& p, Reach& out, bool moving) {
    const glm::vec3 axis = p.Mover().Feet(), knees = axis + p.Mover().Ahead();
    const float     r    = p.Mover().Config().radius, kr = p.Mover().KneesRadius();
    const glm::vec3 fwd  = Flatten(p.Forward()), right = glm::normalize(glm::cross(fwd, kUp));
    const Ragdoll&  rd   = p.GetRagdoll();
    for (int k = 0; k < Ragdoll::PartCount && k < static_cast<int>(rd.Parts().size()); ++k) {
        const RagdollPart& part = rd.Parts()[static_cast<size_t>(k)];
        Support(part, rd.PartPose(k), [&](const glm::vec3& at, float radius) {
            const glm::vec3 d    = Flatten(at - axis);
            const float     past = std::min(glm::length(d) + radius - r, glm::length(Flatten(at - knees)) + radius - kr);
            if (IsArmPart(k) || IsUpperArm(part)) {
                out.arms = std::max(out.arms, past);
                return;
            }
            if (moving && IsLeg(part)) {
                out.stride = std::max(out.stride, past);
                return;
            }
            if (past > out.body) out.body = past, out.worst = part.name, out.worstFront = glm::dot(d, fwd), out.worstSide = glm::dot(d, right);
            out.front = std::max(out.front, glm::dot(d, fwd) + radius);
            out.back  = std::max(out.back, -glm::dot(d, fwd) + radius);
            out.side  = std::max(out.side, std::abs(glm::dot(d, right)) + radius);
        });
    }
}

void FitsBody(Simulation& sim, Report& r) {
    struct Mode {
        const char* name;
        float       move;
        bool        sprint, walk, crouch, aim;
        WeaponModel weapon;
    };
    const Mode modes[] = {
        {"standing", 0.0f, false, false, false, false, WeaponModel::None},
        {"walking", 1.0f, false, true, false, false, WeaponModel::None},
        {"running", 1.0f, false, false, false, false, WeaponModel::None},
        {"sprinting", 1.0f, true, false, false, false, WeaponModel::None},
        {"crouched", 0.0f, false, false, true, false, WeaponModel::None},
        {"crouched walking", 1.0f, false, false, true, false, WeaponModel::None},
        {"rifle aimed", 0.0f, false, false, false, true, WeaponModel::Rifle},
        {"rifle aimed crouched", 0.0f, false, false, true, true, WeaponModel::Rifle},
        {"rifle crouched walking", 1.0f, false, false, true, false, WeaponModel::Rifle},
        {"pistol aimed", 0.0f, false, false, false, true, WeaponModel::Pistol},
    };
    const float radius = sim.Player().Mover().Config().radius;
    for (const Mode& m : modes) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        if (m.weapon != WeaponModel::None) sim.GiveWeapon(p, m.weapon, true);
        Run(sim, 1.2f, [&](float) {
            PlayerControls c = Move(0.0f);
            c.crouch         = m.crouch;
            return c;
        });
        Reach reach;
        Run(sim, 2.5f, [&](float) {
            PlayerControls c = Move(m.move);
            c.sprint = m.sprint, c.walk = m.walk, c.crouch = m.crouch, c.aim = m.aim;
            return c;
        }, nullptr, [&](float t) {
            if (t > 0.8f) Measure(p, reach, m.move > 0.0f);
        });
        std::printf("##   %-24s past the capsules: body %5.3f m (%s at %.2f ahead %.2f aside), arms %5.3f m, striding legs %5.3f m | from the feet: front %4.2f back %4.2f side %4.2f (radius %.2f, knees' capsule %.2f ahead)\n", m.name,
                    reach.body, reach.worst.c_str(), reach.worstFront, reach.worstSide, reach.arms, reach.stride, reach.front, reach.back, reach.side, radius, glm::length(p.Mover().Ahead()));
        r.prefix = m.name;
        // A body that reaches past its capsule goes into the wall the capsule stands against. (The
        // arms reach out: a hand may touch the wall, a weapon keeps out of it its own way. On the
        // move the legs stride past it: walked into a wall the body stops and stands.)
        r.Max(m.move > 0.0f ? "trunk and head past the capsules" : "trunk, head and legs past the capsules", reach.body, 0.03f, "m");
        r.Info("arms past the capsules", reach.arms, "m");
        r.prefix.clear();
    }
}

// The wall's box in the level (built at `centre`): its body.
int WallBody(Simulation& sim, const glm::vec3& centre) {
    for (const LevelBox& b : sim.GetLevel().boxes) {
        if (glm::distance(b.center, centre) < 0.05f) return b.body;
    }
    return -1;
}

void IntoWall(Simulation& sim, Report& r) {
    struct Mode {
        const char* name;
        const char* marker;
        float       height;
        bool        crouch, aim;
        WeaponModel weapon;
        bool        sprint = false;  // from 6 m back, sprinting
        bool        run    = false;  // not walking: at the crouched run
        bool        carry  = false;  // the weapon on the back, not in hand
        float       depth  = 0.0f;   // a hurdle in the climbing row (wood, this thick), met from its "_near" mark (0.7 m in front)
        bool        late   = false;  // standing at the wall first, crouched there after 1.2 s
        float       side   = 0.0f;   // moved this much sideways as well (into the wall at an angle)
    };
    // The cover row (level section 14): thin walls with a mark 0.55 m in front, facing them.
    const Mode modes[] = {
        {"standing into a high wall", "cover2_2", 2.2f, false, false, WeaponModel::None},
        {"crouched into a high wall", "cover2_2", 2.2f, true, false, WeaponModel::None},
        {"crouched with a rifle into a high wall", "cover2_2", 2.2f, true, false, WeaponModel::Rifle},
        {"crouched aiming a rifle into a high wall", "cover2_2", 2.2f, true, true, WeaponModel::Rifle},
        {"crouched with a rifle into a 1.4 m wall", "cover1_4", 1.4f, true, false, WeaponModel::Rifle},
        {"standing aiming a pistol into a high wall", "cover2_2", 2.2f, false, true, WeaponModel::Pistol},
        {"standing aiming a rifle into a high wall", "cover2_2", 2.2f, false, true, WeaponModel::Rifle},
        {"crouched turning to face a high wall", "cover2_2", 2.2f, true, false, WeaponModel::None},
        {"sprinting into a high wall", "cover2_2", 2.2f, false, false, WeaponModel::None, true},
        // Low walls, crouched: the hands and knees come up to the top of them.
        {"crouched into a 1 m wall", "cover1", 1.0f, true, false, WeaponModel::None},
        {"crouched running into a 1 m wall", "cover1", 1.0f, true, false, WeaponModel::None, false, true},
        {"crouched, rifle on the back, into a 1 m wall", "cover1", 1.0f, true, false, WeaponModel::Rifle, false, true, true},
        {"crouched into a 1.2 m wall", "cover1_2", 1.2f, true, false, WeaponModel::None, false, true},
        {"crouched into a 0.75 m wall", "cover0_75", 0.75f, true, false, WeaponModel::None, false, true},
        {"crouched with a rifle into a 1 m wall", "cover1", 1.0f, true, false, WeaponModel::Rifle, false, true},
        // The hurdles of the climbing row (wood walls to be jumped): crouched, they are walls too.
        {"crouched into a 0.6 m hurdle", "trav_hurdle0_6_near", 0.6f, true, false, WeaponModel::None, false, false, false, 0.25f},
        {"crouched into a 0.9 m hurdle", "trav_hurdle0_9_near", 0.9f, true, false, WeaponModel::None, false, false, false, 0.25f},
        {"crouched running into a 1 m hurdle", "trav_hurdle1_near", 1.0f, true, false, WeaponModel::None, false, true, false, 0.25f},
        {"crouched, rifle on the back, into a 1.2 m hurdle", "trav_hurdle1_2_near", 1.2f, true, false, WeaponModel::Rifle, false, true, true, 0.25f},
        {"crouched into a 1 m hurdle 0.5 thick", "trav_hurdle_thick_near", 1.0f, true, false, WeaponModel::None, false, false, false, 0.5f},
        // Crouched where the standing body stopped: the knees come out over the feet.
        {"standing at a 1 m hurdle, then crouched", "trav_hurdle1_near", 1.0f, true, false, WeaponModel::None, false, false, false, 0.25f, true},
        {"standing at a 1 m wall, rifle on the back, then crouched", "cover1", 1.0f, true, false, WeaponModel::Rifle, false, false, true, 0.0f, true},
        // ... and into it at an angle, sliding along it.
        {"crouched into a 0.9 m hurdle at 45 degrees", "trav_hurdle0_9_near", 0.9f, true, false, WeaponModel::None, false, false, false, 0.25f, false, 1.0f},
        {"crouched running into a 1 m wall at 45 degrees", "cover1", 1.0f, true, false, WeaponModel::None, false, true, false, 0.0f, false, -1.0f},
        {"crouched turning to face a 0.6 m hurdle", "trav_hurdle0_6_near", 0.6f, true, false, WeaponModel::None, false, false, false, 0.25f},
        {"running into a 0.6 m hurdle, crouched on arrival", "trav_hurdle0_6_near", 0.6f, true, false, WeaponModel::None, false, true, false, 0.25f, true},
        {"crouched, rifle on the back, turning to face a 1 m hurdle", "trav_hurdle1_near", 1.0f, true, false, WeaponModel::Rifle, false, false, true, 0.25f},
    };
    for (const Mode& m : modes) {
        sim.Reset();
        sim.TeleportPlayerTo(m.marker);
        const Level::Marker* mk = sim.GetLevel().FindMarker(m.marker);
        // (A cover wall stands 0.55 m beyond its mark, 0.25 thick: its face is at the mark's z - 0.55.
        // A hurdle's face is 0.7 m beyond its mark, the other way.)
        const float face = !mk ? 0.0f : m.depth > 0.0f ? mk->pos.z + 0.7f : mk->pos.z - 0.55f;
        const int   wall = mk ? WallBody(sim, {mk->pos.x, m.height * 0.5f, m.depth > 0.0f ? face + 0.5f * m.depth : face - 0.125f}) : -1;
        r.prefix = m.name;
        r.True("the wall is found", wall >= 0);
        if (wall < 0) continue;
        Character& p = sim.Player();
        if (m.weapon != WeaponModel::None) sim.GiveWeapon(p, m.weapon, !m.carry);
        if (m.sprint) sim.TeleportPlayer(mk->pos + glm::vec3(0.0f, 0.0f, 6.0f), mk->yaw);
        Run(sim, 1.0f, [&](float) {
            PlayerControls c = Move(0.0f);
            c.crouch         = m.crouch && !m.late;
            return c;
        });
        float body = 0.0f, arms = 0.0f, worstAt = 0.0f, armsAt = 0.0f;
        int   worst = -1;
        // (Turning to face it: along it sideways first, then a step to it, then still.)
        const bool turning = std::strstr(m.name, "turning") != nullptr;
        Run(sim, 2.5f, [&](float t) {
            PlayerControls c = Move(1.0f, m.side);
            if (turning) c = t < 1.0f ? Move(0.0f, 1.0f) : t < 1.6f ? Move(1.0f) : Move(0.0f);
            c.walk = !m.sprint && !m.run, c.sprint = m.sprint, c.crouch = m.crouch && (!m.late || t > 1.2f), c.aim = m.aim;
            return c;
        }, nullptr, [&](float t) {
            if (t < 0.5f) return;
            const Ragdoll& rd = p.GetRagdoll();
            for (int k = 0; k < Ragdoll::PartCount && k < static_cast<int>(rd.Parts().size()); ++k) {
                const float in = sim.Physics().Overlap(rd.Parts()[static_cast<size_t>(k)].body, wall, 0.0f);
                if (IsArmPart(k)) {
                    if (in > arms) arms = in, armsAt = t;
                } else if (in > body) body = in, worst = k, worstAt = t;
            }
        });
        std::printf("##   %-44s into the wall: body %5.3f m (%s at %.2f s), arms %5.3f m (at %.2f s); feet %.2f m from its face\n", m.name, body, worst >= 0 ? p.GetRagdoll().Parts()[static_cast<size_t>(worst)].name : "-", worstAt, arms, armsAt,
                    std::abs(p.Position().z - face));
        r.Max("trunk, head and legs into the wall", body, 0.02f, "m");
        r.Max("forearms and hands into the wall", arms, 0.04f, "m");
        r.prefix.clear();
    }
}

}  // namespace

std::vector<kit::Scenario> CapsuleScenarios() {
    return {
        {"capsule_fits_body", FitsBody},
        {"capsule_wall", IntoWall},
    };
}
