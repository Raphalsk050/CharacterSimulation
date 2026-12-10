#include "physics/Ragdoll.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include "physics/MuscleJoint.h"
#include <cstring>

namespace loco {

namespace {

const glm::vec3 kX{1.0f, 0.0f, 0.0f};
const glm::vec3 kZ{0.0f, 0.0f, 1.0f};

// Rotation whose +Y axis points along `dir` (capsules run along Y).
glm::quat AlongY(const glm::vec3& dir) { return FromTo(kUp, dir); }

// de Leva (1996), adult male, fractions of the whole body.
constexpr float kMassPelvis = 0.1117f, kMassAbdomen = 0.1633f, kMassChest = 0.1596f, kMassHead = 0.0694f;
constexpr float kMassUpperArm = 0.0271f, kMassForeArm = 0.0162f, kMassHand = 0.0061f;
// How a clothed body slides on the ground: what is measured of people thrown onto a road is 0.45
// to 0.6 (at 0.7 a body that landed moving stopped in three quarters of the way). The hands grip
// more, the soles more still.
constexpr float kSlide = 0.55f;
constexpr float kMassThigh = 0.1416f, kMassShank = 0.0433f, kMassFoot = 0.0137f;

const char* kNames[Ragdoll::PartCount] = {"pelvis", "chest", "head", "upperarm_l", "upperarm_r", "forearm_l", "forearm_r", "thigh_l",
                                          "thigh_r", "calf_l", "calf_r", "foot_l", "foot_r", "abdomen", "hand_l", "hand_r"};

glm::quat Basis(const glm::vec3& x, const glm::vec3& y, const glm::vec3& z) { return glm::normalize(glm::quat_cast(glm::mat3(x, y, z))); }

}  // namespace

const char* RagdollPartName(int part) { return part >= 0 && part < Ragdoll::PartCount ? kNames[part] : "?"; }

const char* RagdollJointName(int part) {
    static const char* const kJoints[Ragdoll::PartCount] = {"",      "chest",   "neck",  "shoulder_l", "shoulder_r", "elbow_l", "elbow_r", "hip_l",
                                                            "hip_r", "knee_l",  "knee_r", "ankle_l",   "ankle_r",    "waist",   "wrist_l", "wrist_r"};
    return part >= 0 && part < Ragdoll::PartCount ? kJoints[part] : "?";
}

static_assert(Ragdoll::PartCount == 16, "RagdollEdits holds one joint per part");

RagdollEdits& RagdollEditsNow() {
    static RagdollEdits edits;
    return edits;
}

JointDesc RagdollEdits::Apply(int part, const JointDesc& built) const {
    JointDesc d = built;
    if (part >= 0 && part < Ragdoll::PartCount && joint[part].on) {
        d.swingY  = joint[part].swingY;
        d.swingZ  = joint[part].swingZ;
        d.twistLo = joint[part].twistLo;
        d.twistHi = joint[part].twistHi;
    }
    if (solverOn) {
        d.limitErp     = limitErp;
        d.limitMargin  = limitMargin;
        d.limitRecover = limitRecover;
        d.iterations   = iterations;
    }
    return d;
}

void Ragdoll::ApplyEdits() {
    if (!world_) return;
    const RagdollEdits& e = RagdollEditsNow();
    for (int i = 0; i < static_cast<int>(parts_.size()); ++i) {
        RagdollPart& p = parts_[i];
        if (p.constraint < 0) continue;
        p.joint = e.Apply(i, p.builtJoint);
        world_->SetJointLimits(p.constraint, p.joint);
    }
}

int Ragdoll::SideOf(int p) {
    switch (p) {
        case UpperArmL: case ForeArmL: case HandL: case ThighL: case CalfL: case FootL: return kLeft;
        case UpperArmR: case ForeArmR: case HandR: case ThighR: case CalfR: case FootR: return kRight;
        default: return -1;
    }
}

RagdollCalibration Ragdoll::Calibrate(const Skeleton& sk, const std::vector<std::vector<Xform>>& poses) {
    RagdollCalibration cal;
    const auto&        m = sk.Map();
    auto fold = [&](int upper, int mid, int end) {
        const Xform& bindUpper = sk[upper].bindGlobal;
        glm::vec3    d0  = glm::conjugate(bindUpper.rot) * SafeNormalize(sk[end].bindGlobal.pos - sk[mid].bindGlobal.pos, -kUp);
        glm::vec3    sum(0.0f);
        int          n = 0;
        for (const auto& g : poses) {
            glm::vec3 d = glm::conjugate(g[upper].rot) * SafeNormalize(g[end].pos - g[mid].pos, -kUp);
            glm::vec3 c = glm::cross(d0, d);
            if (glm::dot(d0, d) > 0.0f && std::asin(std::min(1.0f, glm::length(c))) < 0.5f) continue;
            sum += SafeNormalize(c, glm::vec3(0.0f));
            ++n;
        }
        cal.frames = std::max(cal.frames, n);
        return n >= 50 ? bindUpper.rot * glm::normalize(sum) : glm::vec3(0.0f);
    };
    for (int s = 0; s < 2; ++s) {
        cal.elbowAxis[s] = fold(m.upperArm[s], m.lowerArm[s], m.hand[s]);
        cal.kneeAxis[s]  = fold(m.thigh[s], m.calf[s], m.foot[s]);
    }
    return cal;
}

namespace {

// How far a point (the shape's own space) is outside a ragdoll shape, m (0 inside).
float OutsideShape(const ShapeDesc& s, const glm::vec3& q) {
    switch (s.type) {
        case ShapeDesc::Sphere: return std::max(glm::length(q) - s.radius, 0.0f);
        case ShapeDesc::Capsule: {
            const float y = std::clamp(q.y, -0.5f * s.height, 0.5f * s.height);
            return std::max(glm::length(q - glm::vec3(0.0f, y, 0.0f)) - s.radius, 0.0f);
        }
        case ShapeDesc::Box: return glm::length(glm::max(glm::abs(q) - s.half, glm::vec3(0.0f)));
        default: return 0.0f;
    }
}

float Percentile(std::vector<float> v, float share) {
    if (v.empty()) return 0.0f;
    std::sort(v.begin(), v.end());
    return v[std::min(static_cast<size_t>(share * static_cast<float>(v.size())), v.size() - 1)];
}

}  // namespace

// The shapes a dead body takes (RagdollPart::deadShape, UseDeadShapes), grown to the model's skin
// (Skeleton::BodySkin at the bind pose) as an engine makes a body's shapes from its mesh: each part's
// capsule, sphere or box just wide enough that `share` of the skin it carries (by the bone each
// point follows most) is inside the shapes, no thinner than built and at most `growth` times as wide
// (a box side 2.5 cm more at least: a hand's box is 3.4 cm thick, the fingers curl past it); a
// limb's capsule longer past either end for the skin that follows it there, up to 6 cm an end: the
// point of the elbow (skin of the forearm a few cm up the upper arm, which swings out behind the
// joint as the elbow bends), the buttock under a thigh's top. With the shapes laid out by the height
// alone, up to 6 cm inside the skin of a stocky model, a body lying dead had its head, hips and
// hands 6 to 9 cm into the floor. The feet stay as built (the soles), and the living keep the built
// shapes: their balance, steps and falls were tuned on them (fitted, a stagger went down 7 times in
// 9 instead of 9, and a crate beside a body getting up was pushed 47 cm).
void Ragdoll::FitToSkin(const Skeleton& sk, float share, float growth) {
    const float      scale = sk.Height() / 1.8f;
    std::vector<int> partOf(static_cast<size_t>(sk.Count()), -1);
    const int        hips = parts_[Pelvis].bone;
    for (int b = 0; b < sk.Count(); ++b) {
        bool underHips = false;
        for (int a = b; a >= 0 && !underHips; a = sk[a].parent) underHips = a == hips;
        if (!underHips) continue;  // (IK and attachment bones: no skin of the body)
        for (int a = b; a >= 0; a = sk[a].parent) {
            int found = -1;
            for (int i = 0; i < PartCount && found < 0; ++i)
                if (parts_[static_cast<size_t>(i)].bone == a) found = i;
            if (found >= 0) {
                partOf[static_cast<size_t>(b)] = found;
                break;
            }
        }
    }
    const auto partOfPoint = [&](const SkinVertex& v) {
        int best = 0;
        for (int k = 1; k < 4; ++k)
            if (v.bone[k] >= 0 && v.weight[k] > v.weight[best]) best = k;
        if (v.bone[best] < 0) return -1;
        const int part = partOf[static_cast<size_t>(v.bone[best])];
        return part == FootL || part == FootR ? -1 : part;
    };
    ShapeDesc shape[PartCount];
    for (int i = 0; i < PartCount; ++i) shape[i] = parts_[static_cast<size_t>(i)].shape;
    // Per part: how wide its shape must be for each of its points (0 for one inside some shape).
    std::vector<float> need[PartCount], needAxis[PartCount][3];
    for (const SkinVertex& v : sk.BodySkin()) {
        const int part = partOfPoint(v);
        if (part < 0) continue;
        float outside = 1e9f;
        for (const RagdollPart& o : parts_) outside = std::min(outside, OutsideShape(o.shape, o.bodyBind.Inverse().Apply(v.bind)));
        const RagdollPart& p  = parts_[static_cast<size_t>(part)];
        const glm::vec3    q  = p.bodyBind.Inverse().Apply(v.bind);
        const bool         in = outside <= 0.002f;
        if (p.shape.type == ShapeDesc::Box) {
            for (int a = 0; a < 3; ++a) needAxis[part][a].push_back(in ? 0.0f : std::abs(q[a]));
        } else if (p.shape.type == ShapeDesc::Sphere) {
            need[part].push_back(in ? 0.0f : glm::length(q));
        } else if (p.shape.type == ShapeDesc::Capsule) {
            const float y = std::clamp(q.y, -0.5f * p.shape.height, 0.5f * p.shape.height);
            need[part].push_back(in ? 0.0f : glm::length(q - glm::vec3(0.0f, y, 0.0f)));
        }
    }
    for (int i = 0; i < PartCount; ++i) {
        ShapeDesc& s = shape[i];
        if (s.type == ShapeDesc::Box) {
            for (int a = 0; a < 3; ++a) {
                const float h = s.half[a];
                s.half[a]     = std::clamp(Percentile(needAxis[i][a], share), h, std::max(h * growth, h + 0.025f * scale));
            }
        } else if (s.type == ShapeDesc::Sphere) {
            s.radius = std::clamp(Percentile(need[i], share), s.radius, s.radius * growth);
        } else if (s.type == ShapeDesc::Capsule) {
            const float r = std::clamp(Percentile(need[i], share), s.radius, s.radius * growth);
            s.height      = std::max(s.height - 2.0f * (r - s.radius), 0.02f);
            s.radius      = r;
        }
    }
    // The limbs' capsules longer past their ends, by the part's own points.
    std::vector<float> past[PartCount][2];
    for (const SkinVertex& v : sk.BodySkin()) {
        const int part = partOfPoint(v);
        if (part < 0 || !(IsArm(part) || IsLeg(part)) || shape[part].type != ShapeDesc::Capsule) continue;
        const ShapeDesc& s   = shape[part];
        const glm::vec3  q   = parts_[static_cast<size_t>(part)].bodyBind.Inverse().Apply(v.bind);
        const float      rho = std::sqrt(q.x * q.x + q.z * q.z), over = std::abs(q.y) - 0.5f * s.height;
        const float      e   = over > 0.0f && rho < s.radius ? over - std::sqrt(s.radius * s.radius - rho * rho) : 0.0f;
        past[part][q.y > 0.0f ? 1 : 0].push_back(std::max(e, 0.0f));
        past[part][q.y > 0.0f ? 0 : 1].push_back(0.0f);
    }
    for (int i = 0; i < PartCount; ++i) {
        RagdollPart& p = parts_[static_cast<size_t>(i)];
        p.deadShape    = shape[i];
        if (past[i][0].empty()) continue;
        const float lo = std::min(Percentile(past[i][0], share), 0.06f * scale), hi = std::min(Percentile(past[i][1], share), 0.06f * scale);
        if (lo <= 0.0f && hi <= 0.0f) continue;
        // (Longer at one end than the other: the capsule a child of a compound, moved along its
        // axis, as the body's centre of mass stays where it was.)
        ShapeDesc::CompoundChild c;
        c.kind      = ShapeDesc::CompoundChild::Capsule;
        c.radius    = shape[i].radius;
        c.height    = shape[i].height + lo + hi;
        c.local     = {glm::vec3(0.0f, 0.5f * (hi - lo), 0.0f), kQuatIdentity};
        p.deadShape = ShapeDesc{};
        p.deadShape.type = ShapeDesc::Compound;
        p.deadShape.children.push_back(c);
    }
}

void Ragdoll::Build(PhysicsWorld* world, const Skeleton& sk, int ownerId, float totalMass, const RagdollCalibration* cal) {
    Destroy();
    world_          = world;
    const auto& m   = sk.Map();
    auto        pos = [&](int b) { return sk[b].bindGlobal.pos; };
    parts_.assign(PartCount, RagdollPart{});
    totalMass_ = 0.0f;

    const float scale  = sk.Height() / 1.8f;
    const int   spine0 = m.spineChain.size() >= 2 ? m.spineChain.front() : m.hips;
    if (spine0 == m.hips) std::fprintf(stderr, "[Ragdoll] the spine has fewer than two bones; the abdomen shares the hips bone\n");
    const glm::vec3 neckBase = pos(m.neck >= 0 ? m.neck : m.head);
    const glm::vec3 hipMid   = (pos(m.thigh[kLeft]) + pos(m.thigh[kRight])) * 0.5f;

    auto set = [&](int part, const char* name, int bone, int parent, float massFraction, float friction) {
        RagdollPart& p = parts_[part];
        p.name         = name;
        p.bone         = bone;
        p.parent       = parent;
        p.mass         = massFraction * totalMass;
        p.friction     = friction;
    };
    // A capsule from bone point a to b (the rounded ends stop at the two points).
    auto capsule = [&](int part, const glm::vec3& a, const glm::vec3& b, float radius) {
        glm::vec3    d   = SafeNormalize(b - a, -kUp);
        float        len = glm::length(b - a);
        RagdollPart& p   = parts_[part];
        p.shape.type     = ShapeDesc::Capsule;
        p.shape.radius   = radius;
        p.shape.height   = std::max(len - 2.0f * radius, 0.02f);
        p.bodyBind       = {a + d * (len * 0.5f), AlongY(d)};
    };
    // A capsule lying across the body (left-right), for the trunk.
    auto across = [&](int part, const glm::vec3& centre, float width, float radius) {
        RagdollPart& p = parts_[part];
        p.shape.type   = ShapeDesc::Capsule;
        p.shape.radius = radius;
        p.shape.height = std::max(width - 2.0f * radius, 0.02f);
        p.bodyBind     = {centre, AlongY(kX)};
    };
    auto box = [&](int part, const Xform& pose, const glm::vec3& half) {
        RagdollPart& p = parts_[part];
        p.shape.type   = ShapeDesc::Box;
        p.shape.half   = half;
        p.bodyBind     = pose;
    };

    // --- Trunk and head ---------------------------------------------------------------------
    set(Pelvis, kNames[Pelvis], m.hips, -1, kMassPelvis, kSlide);
    set(Spine, kNames[Spine], spine0, Pelvis, kMassAbdomen, kSlide);
    set(Torso, kNames[Torso], m.chest, Spine, kMassChest, kSlide);
    set(Head, kNames[Head], m.head, Torso, kMassHead, kSlide);
    {
        glm::vec3 lo = hipMid, hi = pos(spine0);
        across(Pelvis, glm::vec3(0.0f, glm::mix(lo.y, hi.y, 0.45f), glm::mix(lo.z, hi.z, 0.5f)), 0.34f * scale, 0.10f * scale);
        glm::vec3 c = (pos(spine0) + pos(m.chest)) * 0.5f;
        across(Spine, c + glm::vec3(0.0f, 0.0f, 0.01f * scale), 0.30f * scale, 0.095f * scale);
        glm::vec3 t = (pos(m.chest) + neckBase) * 0.5f;
        across(Torso, t + glm::vec3(0.0f, -0.01f * scale, 0.01f * scale), 0.38f * scale, 0.12f * scale);
        RagdollPart& h = parts_[Head];
        h.shape.type   = ShapeDesc::Sphere;
        h.shape.radius = 0.105f * scale;
        h.bodyBind     = {pos(m.head) + glm::vec3(0.0f, 0.09f * scale, 0.01f * scale), kQuatIdentity};
    }

    // --- Limbs ----------------------------------------------------------------------------
    glm::vec3 thumbDir[2], palmNormal[2], fingerDir[2];
    for (int s = 0; s < 2; ++s) {
        set(UpperArmL + s, kNames[UpperArmL + s], m.upperArm[s], Torso, kMassUpperArm, kSlide);
        set(ForeArmL + s, kNames[ForeArmL + s], m.lowerArm[s], UpperArmL + s, kMassForeArm, kSlide);
        set(HandL + s, kNames[HandL + s], m.hand[s], ForeArmL + s, kMassHand, 0.7f);
        set(ThighL + s, kNames[ThighL + s], m.thigh[s], Pelvis, kMassThigh, kSlide);
        set(CalfL + s, kNames[CalfL + s], m.calf[s], ThighL + s, kMassShank, kSlide);
        set(FootL + s, kNames[FootL + s], m.foot[s], CalfL + s, kMassFoot, 1.0f);
        capsule(UpperArmL + s, pos(m.upperArm[s]), pos(m.lowerArm[s]), 0.050f * scale);
        capsule(ForeArmL + s, pos(m.lowerArm[s]), pos(m.hand[s]), 0.040f * scale);
        capsule(ThighL + s, pos(m.thigh[s]), pos(m.calf[s]), 0.075f * scale);
        capsule(CalfL + s, pos(m.calf[s]), pos(m.foot[s]), 0.050f * scale);
        // Hand: a flat box from the wrist to the finger tips. X across the palm, Y out of it.
        glm::vec3 wrist = pos(m.hand[s]);
        int       mid   = m.finger[s][2][0] >= 0 ? m.finger[s][2][0] : m.finger[s][1][0];
        glm::vec3 F     = SafeNormalize(mid >= 0 ? pos(mid) - wrist : wrist - pos(m.lowerArm[s]), s ? -kX : kX);
        int       th    = m.finger[s][0][0];
        glm::vec3 Tt    = th >= 0 ? pos(th) - wrist : kFwd;
        glm::vec3 T     = SafeNormalize(Tt - F * glm::dot(Tt, F), kFwd);
        glm::vec3 N     = s == kLeft ? glm::cross(F, T) : glm::cross(T, F);  // out of the palm
        fingerDir[s] = F;
        thumbDir[s]  = T;
        palmNormal[s] = N;
        box(HandL + s, {wrist + F * (0.075f * scale) - N * (0.005f * scale), Basis(glm::cross(N, F), N, F)},
            glm::vec3(0.042f, 0.017f, 0.085f) * scale);
        // Foot: a box under the ankle from the heel to the toe tips, sole on the ground.
        glm::vec3 ankle = pos(m.foot[s]);
        glm::vec3 toe   = m.toe[s] >= 0 ? pos(m.toe[s]) : ankle + glm::vec3(0.0f, -0.07f, 0.14f) * scale;
        float     heel  = ankle.z - 0.06f * scale, tip = toe.z + 0.075f * scale;
        float     halfY = std::max(ankle.y * 0.5f, 0.03f);
        box(FootL + s, {glm::vec3(ankle.x, halfY, (heel + tip) * 0.5f), kQuatIdentity}, glm::vec3(0.05f * scale, halfY, (tip - heel) * 0.5f));
    }

    // (LOCO_RAGDOLL_FIT=0: the dead keep the shapes as laid out by the height alone.)
    static const bool fit = [] {
        const char* v = std::getenv("LOCO_RAGDOLL_FIT");
        return !(v && v[0] == '0');
    }();
    for (auto& p : parts_) p.deadShape = p.shape;
    if (fit) FitToSkin(sk, 0.95f, 1.6f);

    for (int i = 0; i < PartCount; ++i) {
        RagdollPart& p = parts_[i];
        p.boneToBody   = sk[p.bone].bindGlobal.Inverse() * p.bodyBind;
        BodyTag tag{BodyKind::RagdollBone, ownerId, i};
        p.restitution  = i == Head ? 0.30f : (i == HandL || i == HandR || i == ForeArmL || i == ForeArmR || i == CalfL || i == CalfR) ? 0.28f
                         : (i == UpperArmL || i == UpperArmR) ? 0.20f : (i == ThighL || i == ThighR) ? 0.15f : (i == FootL || i == FootR) ? 0.05f : 0.10f;
        p.body = world_->AddBody(p.shape, p.bodyBind, p.mass, Layer::Ragdoll, 0, tag, p.friction, p.restitution);
        world_->SetKinematic(p.body, true);
        // A sole grips against twisting too (a patch, not a point): without it a planted foot
        // turns in place under the body's twist.
        if (i == FootL || i == FootR) world_->SetTorsionFriction(p.body, 0.06f * scale);
        totalMass_ += p.mass;
    }

    // --- Joints ---------------------------------------------------------------------------
    // A ball joint's frame has X along the limb's "neutral" direction, the middle of its range,
    // and Y about the axis the joint flexes on. The child's frame is the same frame with the
    // child turned to the neutral direction, so that the frames coincide in the middle of the
    // range and the limits are symmetric around it.
    auto ball = [&](int part, const glm::vec3& pivot, const glm::vec3& bindDir, const glm::vec3& neutral, const glm::vec3& flexAxis,
                    float swingY, float swingZ, float twistLo, float twistHi, bool box = false) {
        RagdollPart& p = parts_[part];
        glm::vec3    X = glm::normalize(neutral);
        glm::vec3    Y = SafeNormalize(flexAxis - X * glm::dot(flexAxis, X), glm::abs(X.y) < 0.9f ? kUp : kFwd);
        Xform        J{pivot, Basis(X, Y, glm::cross(X, Y))};
        glm::quat    R = FromTo(bindDir, neutral);
        Xform        childNeutral{pivot + R * (p.bodyBind.pos - pivot), glm::normalize(R * p.bodyBind.rot)};
        p.frameA         = parts_[p.parent].bodyBind.Inverse() * J;
        p.frameB         = childNeutral.Inverse() * J;
        p.joint.hinge    = false;
        p.joint.swingY   = swingY;
        p.joint.swingZ   = swingZ;
        p.joint.twistLo  = twistLo;
        p.joint.twistHi  = twistHi;
        p.joint.boxSwing = box;
        p.builtJoint     = p.joint;
        p.joint          = RagdollEditsNow().Apply(part, p.builtJoint);
        p.constraint     = world_->AddJoint(parts_[p.parent].body, p.body, p.frameA, p.frameB, p.joint);
    };
    // `dir` turned by `angle` about `axis` (the middle of a range that is not centred on the bind).
    auto bent = [](const glm::vec3& dir, const glm::vec3& axis, float angle) { return glm::angleAxis(angle, glm::normalize(axis)) * dir; };
    // Ranges: anatomical, and wide enough to hold every clip of the animation set
    // (`loco_tests body` checks both). Flexion is about the left (+X) axis: positive bends forwards.
    const bool strict = cal && cal->hinges;
    // This rig puts most of the back's bend between the abdomen and the chest. With the stricter
    // limits the back arches 48 degrees at most (17 at the waist, 31 at the chest) instead of 69,
    // what the clips use (aiming straight up is the furthest back, a knock-back the furthest forward).
    if (strict) {
        ball(Spine, pos(spine0), kUp, bent(kUp, kX, 0.10f), kX, 0.40f, 0.25f, -0.25f, 0.25f);
        ball(Torso, pos(m.chest), kUp, bent(kUp, kX, 0.55f), kX, 1.10f, 0.55f, -0.85f, 0.85f);
    } else {
        ball(Spine, pos(spine0), kUp, kUp, kX, 0.50f, 0.35f, -0.40f, 0.40f);
        ball(Torso, pos(m.chest), kUp, bent(kUp, kX, 0.35f), kX, 1.05f, 0.55f, -0.85f, 0.85f);
    }
    ball(Head, neckBase, kUp, bent(kUp, kX, 0.15f), kX, 0.95f, 0.65f, -1.25f, 1.25f);
    for (int s = 0; s < 2; ++s) {
        const float side = s == kLeft ? 1.0f : -1.0f;
        // Shoulder: a wide cone around "forward, out and down" (it holds the arm hanging, held
        // out in front, out to the side and folded across the chest).
        glm::vec3 armBind = SafeNormalize(pos(m.lowerArm[s]) - pos(m.upperArm[s]), kX * side);
        glm::vec3 armMid  = glm::normalize(glm::vec3(0.50f * side, -0.35f, 0.55f));
        ball(UpperArmL + s, pos(m.upperArm[s]), armBind, armMid, glm::cross(armMid, kUp), 1.90f, 1.65f, -1.50f, 1.50f);
        // Elbow: folds forwards (the hand comes to the front) about the axis across the arm, from
        // straight to 2.5 rad, with the forearm's roll in the twist. That axis depends on how the
        // arm is held in the bind pose: straight down on a T-pose arm's left side, 45 degrees off
        // it on an A-pose arm (taking "down" there bends the elbow sideways). A narrow cone rather
        // than a hinge: some rigs roll the forearm bone.
        glm::vec3 foreBind  = SafeNormalize(pos(m.hand[s]) - pos(m.lowerArm[s]), armBind);
        glm::vec3 elbowAxis = SafeNormalize(glm::cross(armBind, kFwd), s == kLeft ? -kUp : kUp);
        elbowAxis           = SafeNormalize(elbowAxis - foreBind * glm::dot(elbowAxis, foreBind), elbowAxis);
        if (cal && glm::dot(cal->elbowAxis[s], elbowAxis) > 0.8f) elbowAxis = glm::normalize(cal->elbowAxis[s] - foreBind * glm::dot(cal->elbowAxis[s], foreBind));
        // The rig's forearm bends up to ~25 degrees off the elbow's plane and rolls further one way
        // than the other (mirrored between the arms).
        // Clips cleaned to fold on one axis (HingeClean): a real elbow, 7 degrees of play sideways
        // and 20 of roll either way (the hand's turning is the wrist joint's).
        // The range runs from the straight arm (6 degrees past it) to 150 of flexion, counted from the
        // upper arm's line: an A-pose bind already has the elbow bent (27 degrees on the UEFN rig).
        // (The bend and the play across it on one ellipse, unlike the knee: bounded each on its own,
        // forearms and hands of six bodies shot dead came back off the floor at 0.13 of the speed
        // they landed at, against 0.19 on the ellipse; bone landing on a hard floor comes back at
        // 0.17 or more. physical_limb_impact.)
        if (cal && cal->hinges) ball(ForeArmL + s, pos(m.lowerArm[s]), foreBind, bent(armBind, elbowAxis, 1.25f), elbowAxis, 1.35f, 0.12f, -0.35f, 0.35f);
        else
            ball(ForeArmL + s, pos(m.lowerArm[s]), foreBind, bent(foreBind, elbowAxis, 1.2f), elbowAxis, 1.30f, 0.45f, s == kLeft ? -2.00f : -0.75f,
                 s == kLeft ? 0.75f : 2.00f);
        parts_[ForeArmL + s].hingeAxis = glm::conjugate(parts_[UpperArmL + s].bodyBind.rot) * elbowAxis;
        // Wrist: flexion about the thumb axis, a little side bend, and the rest of the forearm's roll.
        ball(HandL + s, pos(m.hand[s]), fingerDir[s], fingerDir[s], thumbDir[s], 1.15f, 0.50f, s == kLeft ? -2.35f : -1.80f, s == kLeft ? 1.80f : 2.35f);
        // Hip: from 35 degrees behind to 140 in front, out and in, turned in and out.
        glm::vec3 legBind = SafeNormalize(pos(m.calf[s]) - pos(m.thigh[s]), -kUp);
        glm::vec3 legMid  = bent(glm::normalize(glm::vec3(0.12f * side, -1.0f, 0.0f)), -kX, 0.95f);
        ball(ThighL + s, pos(m.thigh[s]), legBind, legMid, kX, 1.55f, 0.75f, -0.85f, 0.85f);
        // Knee: folds backwards about +X, from slightly past straight to 2.5 rad, with some roll
        // of the shin.
        glm::vec3 shinBind = SafeNormalize(pos(m.foot[s]) - pos(m.calf[s]), -kUp);
        glm::vec3 kneeAxis = glm::normalize(glm::cross(kFwd, shinBind));
        if (cal && glm::dot(cal->kneeAxis[s], kneeAxis) > 0.8f) kneeAxis = glm::normalize(cal->kneeAxis[s] - shinBind * glm::dot(cal->kneeAxis[s], shinBind));
        // With cleaned clips the knee is a hinge too: 6 degrees sideways, 14 of shin roll. The bend
        // and the play across it bounded each on its own (JointDesc::boxSwing): on one ellipse, the
        // trunks of six bodies shot dead came back off the floor at 0.34 of their landing speed and
        // took 4.1 s to lie still, against 0.12 and 2.0 s (physical_limb_impact).
        // From the straight leg (6 degrees past it) to 175 of flexion (the heel kick of the sprint clip; thigh and shin collide well before).
        if (cal && cal->hinges) ball(CalfL + s, pos(m.calf[s]), shinBind, bent(legBind, kneeAxis, 1.48f), kneeAxis, 1.58f, 0.10f, -0.25f, 0.25f, true);
        else ball(CalfL + s, pos(m.calf[s]), shinBind, bent(shinBind, kneeAxis, 1.2f), kneeAxis, 1.30f, 0.35f, -0.70f, 0.70f, true);
        parts_[CalfL + s].hingeAxis = glm::conjugate(parts_[ThighL + s].bodyBind.rot) * kneeAxis;
        // Ankle: X along the foot. Up 55 degrees (a deep crouch) to down 50, toes in and out,
        // the sole rolled in and out.
        ball(FootL + s, pos(m.foot[s]), kFwd, bent(kFwd, kX, -0.05f), kX, 0.92f, 0.55f, -0.55f, 0.55f);
    }
    // Postural support: the world (frame = identity) to the body's own frame, so the joint's
    // relative rotation is the body's world rotation.
    JointDesc support;
    support.angularOnly = true;
    support.iterations  = 12;
    support_[0]         = world_->AddJoint(-1, parts_[Pelvis].body, Xform{}, Xform{}, support);
    support_[1]         = world_->AddJoint(-1, parts_[Torso].body, Xform{}, Xform{}, support);
    supportOn_          = false;
    simulated_ = false;
    selfMask_  = 0;
    selfPairs_ = 0;
    ignored_.clear();
}

void Ragdoll::SetupSelfCollision(const Skeleton& sk, const std::vector<Xform>& rest) {
    if (parts_.empty()) return;
    (void)sk;
    for (const auto& [a, b] : ignored_) world_->IgnorePair(parts_[a].body, parts_[b].body, false);
    ignored_.clear();
    // Put the bodies in the rest pose, test every pair, put them back.
    std::vector<Xform> saved(parts_.size());
    for (size_t i = 0; i < parts_.size(); ++i) {
        saved[i] = world_->GetPose(parts_[i].body);
        world_->SetPose(parts_[i].body, rest[parts_[i].bone] * parts_[i].boneToBody);
    }
    selfPairs_ = 0;
    for (int a = 0; a < PartCount; ++a) {
        for (int b = a + 1; b < PartCount; ++b) {
            bool neighbours = parts_[a].parent == b || parts_[b].parent == a;
            if (neighbours) continue;  // the joint already keeps them apart
            if (world_->Overlap(parts_[a].body, parts_[b].body, 0.02f) > -0.01f) {
                world_->IgnorePair(parts_[a].body, parts_[b].body, true);
                ignored_.push_back({a, b});
            } else {
                ++selfPairs_;
            }
        }
    }
    for (size_t i = 0; i < parts_.size(); ++i) world_->SetPose(parts_[i].body, saved[i]);
    selfMask_ = Layer::Ragdoll;
}

void Ragdoll::Destroy() {
    if (world_) {
        for (auto& p : parts_) {
            if (p.body >= 0) world_->RemoveBody(p.body);  // also removes its constraints
        }
    }
    parts_.clear();
    ignored_.clear();
    pressed_.clear();
    support_[0] = support_[1] = -1;  // removed with their bodies
    supportOn_  = false;
    simulated_  = false;
    deadShapes_ = false;
}

void Ragdoll::DriveKinematic(const Xform& charWorld, const std::vector<Xform>& globals, float dt) {
    if (simulated_) return;
    const size_t n = parts_.size();
    if (kinPrev_.size() != n) {
        kinPrev_.assign(n, Xform{});
        kinLin_.assign(n, glm::vec3(0.0f));
        kinAng_.assign(n, glm::vec3(0.0f));
        kinValid_ = false;
    }
    for (size_t i = 0; i < n; ++i) {
        const RagdollPart& p = parts_[i];
        const Xform        t = charWorld * globals[p.bone] * p.boneToBody;
        // The first placement after the body was simulated has no motion to measure yet: nothing.
        // (Left as they were, a body knocked over again a tick after it got up started off with the
        // speeds its parts had in the animation before its last fall.)
        if (!kinValid_) kinLin_[i] = kinAng_[i] = glm::vec3(0.0f);
        if (kinValid_ && dt > 0.0f) {
            glm::vec3 d = t.pos - kinPrev_[i].pos;
            if (glm::length(d) > 1.0f) {
                kinLin_[i] = kinAng_[i] = glm::vec3(0.0f);  // a cut (teleport), not a motion
            } else {
                kinLin_[i]   = d / dt;
                glm::quat dq = glm::normalize(t.rot * glm::conjugate(kinPrev_[i].rot));
                if (dq.w < 0.0f) dq = -dq;
                float     s  = glm::length(glm::vec3(dq.x, dq.y, dq.z));
                kinAng_[i]   = s > 1e-6f ? glm::vec3(dq.x, dq.y, dq.z) / s * (2.0f * std::atan2(s, dq.w) / dt) : glm::vec3(0.0f);
            }
        }
        kinPrev_[i] = t;
        world_->MoveKinematic(p.body, t);
    }
    kinValid_ = true;
}

void Ragdoll::Activate() {
    if (simulated_ || parts_.empty()) return;
    // The fall starts with the momentum of the animation: every part moving as it last did. Limbs
    // are limited in how fast they move against the whole (a pop in the pose is not a swing).
    const size_t           n = parts_.size();
    std::vector<glm::vec3> lin(n), ang(n);
    glm::vec3              momentum(0.0f);
    float                  mass = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        const bool ours = kinValid_ && kinLin_.size() == n;
        lin[i]          = ours ? kinLin_[i] : world_->LinearVelocity(parts_[i].body);
        ang[i]          = ours ? kinAng_[i] : world_->AngularVelocity(parts_[i].body);
        momentum += lin[i] * parts_[i].mass;
        mass += parts_[i].mass;
    }
    const glm::vec3 whole = mass > 0.0f ? momentum / mass : glm::vec3(0.0f);
    for (size_t i = 0; i < n; ++i) {
        RagdollPart& p = parts_[i];
        world_->SetLayer(p.body, Layer::Ragdoll, Layer::Static | Layer::Prop | Layer::Vehicle | selfMask_);
        world_->SetKinematic(p.body, false, p.mass);
        world_->SetDamping(p.body, 0.02f, 0.2f);
        // Light end parts get a floor on their rotational inertia (solver stability).
        glm::vec3 inertia = world_->LocalInertia(p.body);
        world_->SetInertia(p.body, glm::max(inertia, glm::vec3(0.0025f)));
        glm::vec3 rel = lin[i] - whole;
        float     l = glm::length(rel), a = glm::length(ang[i]);
        if (l > 8.0f) rel *= 8.0f / l;
        if (a > 20.0f) ang[i] *= 20.0f / a;
        world_->SetVelocity(p.body, whole + rel, ang[i]);
        world_->KeepAwake(p.body, true);
        p.hasLastTarget = false;
    }
    // Parts the pose has pressed into each other (forearms on the chest round a carried crate, a
    // hand on the hip, an arm across the body aiming): left to collide, the solver throws them apart
    // in the first substep. They pass through each other until they have come a centimetre apart.
    PressOverlapping();
    Relax(0.0f, 0.0f);
    simulated_ = true;
}

void Ragdoll::PressOverlapping() {
    if (!selfMask_) return;
    for (int a = 0; a < PartCount; ++a) {
        for (int b = a + 1; b < PartCount; ++b) {
            if (parts_[a].parent == b || parts_[b].parent == a) continue;
            const std::pair<int, int> ab{a, b};
            if (std::find(ignored_.begin(), ignored_.end(), ab) != ignored_.end()) continue;
            if (std::find(pressed_.begin(), pressed_.end(), ab) != pressed_.end()) continue;
            if (world_->Overlap(parts_[a].body, parts_[b].body, 0.02f) <= 0.0f) continue;
            world_->IgnorePair(parts_[a].body, parts_[b].body, true);
            pressed_.push_back(ab);
        }
    }
}

void Ragdoll::UseDeadShapes(bool on) {
    if (on == deadShapes_ || parts_.empty() || !world_) return;
    deadShapes_ = on;
    for (auto& p : parts_)
        if (p.body >= 0) world_->SetShape(p.body, on ? p.deadShape : p.shape);
    // Grown, parts the pose has close together (a hand on the thigh, the arms on the chest) are
    // pressed into each other: they pass through each other until apart, as at Activate.
    if (on) PressOverlapping();
}

void Ragdoll::FreePressedPairs() {
    for (size_t i = 0; i < pressed_.size();) {
        const auto [a, b] = pressed_[i];
        if (world_->Overlap(parts_[a].body, parts_[b].body, 0.02f) < -0.01f) {
            world_->IgnorePair(parts_[a].body, parts_[b].body, false);
            pressed_[i] = pressed_.back();
            pressed_.pop_back();
        } else {
            ++i;
        }
    }
}

void Ragdoll::AddVelocity(const glm::vec3& dv) {
    if (!simulated_) return;
    for (auto& p : parts_) world_->SetVelocity(p.body, world_->LinearVelocity(p.body) + dv, world_->AngularVelocity(p.body));
}

void Ragdoll::SetVelocity(const glm::vec3& v) {
    if (!simulated_) return;
    for (auto& p : parts_) world_->SetVelocity(p.body, v, glm::vec3(0.0f));
}

void Ragdoll::ForgetTargets() {
    for (auto& p : parts_) p.hasLastTarget = false;
}

void Ragdoll::Deactivate() {
    if (!simulated_) return;
    kinValid_ = false;  // the next animated placement starts the record afresh
    for (const auto& [a, b] : pressed_) world_->IgnorePair(parts_[a].body, parts_[b].body, false);
    pressed_.clear();
    for (auto& p : parts_) {
        world_->SetKinematic(p.body, true);
        world_->SetLayer(p.body, Layer::Ragdoll, 0);
        p.hasLastTarget = false;
    }
    Relax(0.0f, 0.0f);
    simulated_ = false;
}

void Ragdoll::Sleep() {
    if (!simulated_) return;
    Relax(0.0f, 0.0f);
    for (auto& p : parts_) world_->Sleep(p.body);
}

bool Ragdoll::Asleep() const {
    if (!simulated_ || parts_.empty()) return false;
    for (const auto& p : parts_) {
        if (!world_->Asleep(p.body)) return false;
    }
    return true;
}

void Ragdoll::KeepAwake() {
    if (!simulated_) return;
    for (auto& p : parts_) world_->KeepAwake(p.body, true);
}

void Ragdoll::Drive(const glm::quat* targetRot, const unsigned char* mode, const Muscle* muscles, float dt) {
    if (!simulated_) return;
    if (!pressed_.empty()) FreePressedPairs();
    // What each arm joint and the neck turn: the parts below it, about the joint. A muscle's Hz and
    // damping ratio are what the limb does only with its spring and damper set for that load (the
    // soft rows take a torque per radian). At one setting for every joint (kDriveSoft: 2 kg m^2, a
    // leg's or the trunk's order), a hand (a hundredth of that) answered at some 70 Hz instead of
    // 3.5, heavily over-damped: arms and head moved as stiff servos, never swinging. The legs and
    // the trunk keep the old setting (their tuning was searched with it, and is close to their load).
    float inertia[PartCount] = {};
    if (inertiaDrives) {
        for (int i = 0; i < PartCount; ++i) {
            if (!(IsArm(i) || i == Head)) continue;
            const glm::vec3 pivot = JointPivot(i);
            float           sum   = 0.0f;
            for (int k = 0; k < PartCount; ++k) {
                bool below = false;
                for (int a = k; a >= 0; a = parts_[a].parent) below = below || a == i;
                if (!below) continue;
                const glm::vec3 local = world_->LocalInertia(parts_[k].body);
                const glm::vec3 c     = world_->GetPose(parts_[k].body).pos;
                sum += parts_[k].mass * glm::dot(c - pivot, c - pivot) + (local.x + local.y + local.z) / 3.0f;
            }
            inertia[i] = sum;
        }
    }
    for (int i = 0; i < PartCount; ++i) {
        RagdollPart& p = parts_[i];
        if (p.constraint < 0) continue;
        const Muscle& mu = muscles[i];
        JointDrive    d;
        const int m         = mode ? mode[i] : DriveLocal;
        glm::quat parentRot = m == DriveKeepChild ? world_->GetPose(parts_[p.parent].body).rot : targetRot[p.parent];
        glm::quat childRot  = m == DriveKeepParent ? world_->GetPose(p.body).rot : targetRot[i];
        glm::quat q         = glm::normalize(glm::conjugate(p.frameA.rot) * glm::conjugate(parentRot) * childRot * p.frameB.rot);
        // An aim past the joint's limits is aimed at the nearest place inside them: the muscle
        // would otherwise pull at its full strength into the limit every substep, the limit row
        // pushing back (a stiff joint, and one that shivers).
        q = ClampToLimits(p.joint, q, std::max(0.02f, mu.endZone));
        if (p.hasLastTarget && glm::dot(q, p.lastTarget) < 0.0f) q = -q;
        d.target = q;
        if (m == DriveKeepParent) {
            // The joint turns as the part turns now, less the turn the parent's target makes: the
            // parent ends up following its target, not the part (no lag from differencing poses).
            glm::quat qa  = world_->GetPose(parts_[p.parent].body).rot * p.frameA.rot;
            glm::vec3 wpt = p.hasLastTarget && dt > 0.0f ? QuatToScaledAxis(QuatAbs(targetRot[p.parent] * glm::conjugate(p.lastParentTarget))) / dt
                                                         : glm::vec3(0.0f);
            glm::vec3 v   = glm::conjugate(qa) * (PartAngularVelocity(i) - wpt);
            float     n   = glm::length(v);
            d.targetVel   = n > 12.0f ? v * (12.0f / n) : v;
        } else if (!mu.still && p.hasLastTarget && dt > 0.0f) {
            glm::vec3 v = QuatToScaledAxis(q * glm::conjugate(p.lastTarget)) / dt;
            float     n = glm::length(v);
            d.targetVel = n > 12.0f ? v * (12.0f / n) : v;
        }
        p.lastParentTarget = targetRot[p.parent];
        p.lastTarget    = q;
        p.hasLastTarget = true;
        float w     = kTwoPi * mu.hertz;
        // (The soft rows scale stiffness and damping by kDriveSoft: set here so that they come out
        // scaled by the load instead. The extra damping stays as it was: a resistance in N m s.)
        const float load = inertia[i] > 0.0f ? inertia[i] / kDriveSoft : 1.0f;
        d.stiffness = w * w * load;
        d.damping   = 2.0f * mu.ratio * w * load + mu.damping;
        d.maxTorque = mu.maxTorque;
        d.axisShare = mu.axisShare;
        world_->SetJointDrive(p.constraint, d);
    }
}

void Ragdoll::HoldPose(const Xform& charWorld, const std::vector<Xform>& globals, const Muscle& m, float dt) {
    glm::quat rot[PartCount];
    Muscle    mus[PartCount];
    for (int i = 0; i < PartCount; ++i) {
        rot[i] = BodyRotFromBone(i, (charWorld * globals[parts_[i].bone]).rot);
        mus[i] = m;
    }
    Drive(rot, nullptr, mus, dt);
}

void Ragdoll::Relax(float damping, float maxTorque) {
    for (auto& p : parts_) {
        if (p.constraint < 0) continue;
        JointDrive d;
        d.damping   = damping;
        d.maxTorque = maxTorque;
        d.target    = world_->GetJointState(p.constraint).relative;
        world_->SetJointDrive(p.constraint, d);
        p.hasLastTarget = false;
    }
    for (int j : support_) world_->SetJointDrive(j, JointDrive{});
    supportOn_ = false;
}

void Ragdoll::Support(const glm::quat& pelvisRot, const glm::quat& chestRot, float pelvisTorque, float chestTorque, float hertz, float dt) {
    if (!simulated_ || support_[0] < 0) return;
    const glm::quat aim[2]    = {glm::normalize(pelvisRot), glm::normalize(chestRot)};
    const float     torque[2] = {pelvisTorque, chestTorque};
    const float     w         = kTwoPi * hertz;
    for (int k = 0; k < 2; ++k) {
        JointDrive d;
        glm::quat  q = aim[k];
        if (supportOn_ && glm::dot(q, supportLast_[k]) < 0.0f) q = -q;
        d.target = q;
        if (supportOn_ && dt > 0.0f) {
            glm::vec3 v = QuatToScaledAxis(q * glm::conjugate(supportLast_[k])) / dt;
            float     n = glm::length(v);
            d.targetVel = n > 8.0f ? v * (8.0f / n) : v;
        }
        d.stiffness      = w * w;
        d.damping        = 2.0f * w;
        d.maxTorque      = std::max(0.0f, torque[k]);
        supportLast_[k]  = q;
        world_->SetJointDrive(support_[k], d);
    }
    supportOn_ = pelvisTorque > 0.0f || chestTorque > 0.0f;
}

void Ragdoll::ReadPose(const Skeleton& sk, const Xform& charWorld, Pose& pose) const {
    if (parts_.empty()) return;
    std::vector<int> partOfBone(static_cast<size_t>(sk.Count()), -1);
    for (int i = 0; i < static_cast<int>(parts_.size()); ++i) partOfBone[parts_[i].bone] = i;
    Xform              inv = charWorld.Inverse();
    std::vector<Xform> g(static_cast<size_t>(sk.Count()));
    for (int b : sk.Order()) {
        int   p      = sk[b].parent;
        Xform parent = p < 0 ? Xform{} : g[p];
        if (partOfBone[b] >= 0) {
            const RagdollPart& part = parts_[partOfBone[b]];
            Xform bone = inv * (world_->GetPose(part.body) * part.boneToBody.Inverse());
            pose.local[b].rot = glm::normalize(glm::conjugate(parent.rot) * bone.rot);
            // Only the pelvis carries translation; every other bone keeps its length.
            if (partOfBone[b] == Pelvis) pose.local[b].pos = parent.Inverse().Apply(bone.pos);
        }
        g[b] = p < 0 ? pose.local[b] : parent * pose.local[b];
    }
}

void Ragdoll::ApplyImpulse(int part, const glm::vec3& impulse, const glm::vec3& worldPoint) {
    if (part < 0 || part >= static_cast<int>(parts_.size())) return;
    world_->ApplyImpulse(parts_[part].body, impulse, worldPoint);
}

void Ragdoll::ApplyHit(int part, const glm::vec3& impulse, const glm::vec3& worldPoint, float maxPartSpeed) {
    if (part < 0 || part >= static_cast<int>(parts_.size())) part = Torso;
    float total = glm::length(impulse);
    if (total < 1e-5f) return;
    glm::vec3 dir   = impulse / total;
    float     local = std::min(total, maxPartSpeed * parts_[part].mass);
    world_->ApplyImpulse(parts_[part].body, dir * local, worldPoint);
    if (total > local) ApplyImpulseAll(dir * ((total - local) / totalMass_));
}

void Ragdoll::ApplyImpulseAll(const glm::vec3& dv) {
    for (auto& p : parts_) world_->ApplyCentralImpulse(p.body, dv * p.mass);
}

void Ragdoll::ClampSpeeds(float maxLinear, float maxAngular) {
    if (!simulated_) return;
    // Limbs are limited in how fast they move against the body as a whole, not in the world: a
    // body falling 10 m or thrown by a car goes faster than any limb may whip, and must keep it.
    glm::vec3 momentum(0.0f);
    float     mass = 0.0f;
    for (const auto& p : parts_) {
        momentum += world_->LinearVelocity(p.body) * p.mass;
        mass += p.mass;
    }
    glm::vec3   whole = mass > 0.0f ? momentum / mass : glm::vec3(0.0f);
    const float maxWhole = 45.0f;  // m/s, about a falling body's terminal speed
    float       w        = glm::length(whole);
    glm::vec3   wholeNew = w > maxWhole ? whole * (maxWhole / w) : whole;
    for (auto& p : parts_) {
        glm::vec3 lin = world_->LinearVelocity(p.body), ang = world_->AngularVelocity(p.body);
        glm::vec3 rel = lin - whole;
        float     l = glm::length(rel), a = glm::length(ang);
        if (l <= maxLinear && a <= maxAngular && w <= maxWhole) continue;
        if (l > maxLinear) rel *= maxLinear / l;
        if (a > maxAngular) ang *= maxAngular / a;
        world_->SetVelocity(p.body, wholeNew + rel, ang);
    }
}

int Ragdoll::PartOfBody(int bodyId) const {
    for (int i = 0; i < static_cast<int>(parts_.size()); ++i) {
        if (parts_[i].body == bodyId) return i;
    }
    return -1;
}

Xform     Ragdoll::PartPose(int part) const { return world_->GetPose(parts_[part].body); }
glm::vec3 Ragdoll::JointPivot(int part) const { return PartPose(part).Apply(parts_[part].frameB.pos); }
void      Ragdoll::AddJointTorque(int part, const glm::vec3& torque) {
    const RagdollPart& p = parts_[part];
    if (!simulated_ || p.parent < 0) return;
    world_->ApplyTorque(p.body, torque);
    world_->ApplyTorque(parts_[p.parent].body, -torque);
}
glm::vec3 Ragdoll::PartVelocity(int part) const { return world_->LinearVelocity(parts_[part].body); }
glm::vec3 Ragdoll::PartAngularVelocity(int part) const { return world_->AngularVelocity(parts_[part].body); }
Xform     Ragdoll::BoneWorld(int part) const { return world_->GetPose(parts_[part].body) * parts_[part].boneToBody.Inverse(); }

float Ragdoll::HingeFlex(int part) const {
    const RagdollPart& p = parts_[part];
    if (p.parent < 0 || glm::length(p.hingeAxis) < 0.5f) return 0.0f;
    Xform     parent = world_->GetPose(parts_[p.parent].body), child = world_->GetPose(p.body);
    glm::vec3 a = parent.rot * kUp, b = child.rot * kUp;  // both capsules run along their +Y
    return glm::dot(glm::cross(a, b), parent.rot * p.hingeAxis);
}

JointState Ragdoll::Joint(int part) const {
    if (part < 0 || part >= static_cast<int>(parts_.size()) || parts_[part].constraint < 0) return {};
    return world_->GetJointState(parts_[part].constraint);
}

JointMeasure Ragdoll::PoseJoint(int part, const std::vector<Xform>& globals) const {
    const RagdollPart& p = parts_[part];
    if (p.parent < 0) return {};
    const RagdollPart& q = parts_[p.parent];
    glm::quat          a = (globals[q.bone] * q.boneToBody * p.frameA).rot;
    glm::quat          b = (globals[p.bone] * p.boneToBody * p.frameB).rot;
    return MeasureJoint(p.joint, a, b);
}

float Ragdoll::MaxSpeed() const {
    float v = 0.0f;
    for (const auto& p : parts_) v = std::max(v, glm::length(world_->LinearVelocity(p.body)));
    return v;
}

glm::vec3 Ragdoll::CentreOfMass() const {
    glm::vec3 c(0.0f);
    for (const auto& p : parts_) c += world_->GetPose(p.body).pos * p.mass;
    return totalMass_ > 0.0f ? c / totalMass_ : c;
}

glm::vec3 Ragdoll::LinearMomentum() const {
    glm::vec3 m(0.0f);
    for (const auto& p : parts_) m += world_->LinearVelocity(p.body) * p.mass;
    return m;
}

glm::vec3 Ragdoll::ComVelocity() const { return totalMass_ > 0.0f ? LinearMomentum() / totalMass_ : glm::vec3(0.0f); }

glm::vec3 Ragdoll::AngularMomentum(const glm::vec3& about) const {
    glm::vec3 L(0.0f);
    for (const auto& p : parts_) {
        Xform     x = world_->GetPose(p.body);
        glm::vec3 I = world_->LocalInertia(p.body);
        glm::vec3 w = glm::conjugate(x.rot) * world_->AngularVelocity(p.body);
        L += p.mass * glm::cross(x.pos - about, world_->LinearVelocity(p.body)) + x.rot * (I * w);
    }
    return L;
}

}  // namespace loco
