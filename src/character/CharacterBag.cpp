// The bag worn on the back: held where its wear layout puts it (world/BagWear.h, set by hand in
// the Bag fit editor) and stepped each tick (a soft one: physics/SoftBag.h, its body giving and
// swinging round that place); its strap fixed on the body and taut to the bag.

#include <algorithm>
#include <cmath>
#include <map>

#include "character/Character.h"
#include "sim/Simulation.h"

namespace loco {

namespace {

// One slice of the back as the skin has it (bind pose): its height, the rearmost of the skin
// there, how wide the back is, the bone that carries it.
struct BackSlice {
    float y = 0.0f, rear = 0.0f, halfWide = 0.0f;
    int   bone = -1;
};

// The back from the buttocks to the shoulders, a slice every `step`: the trunk's skin (its
// vertices on the hips, the spine, the chest, the collarbones, and the thighs' top: the buttocks).
std::vector<BackSlice> BackOf(const Skeleton& sk, float y0, float y1, float step, float scale) {
    const auto&     m = sk.Map();
    std::map<int, int> carry;  // bone -> the trunk bone that carries the slice
    carry[m.hips]  = m.hips;
    carry[m.chest] = m.chest;
    for (int b : m.spineChain) carry[b] = b;
    for (int s = 0; s < 2; ++s) {
        if (m.clavicle[s] >= 0) carry[m.clavicle[s]] = m.chest;
        if (m.thigh[s] >= 0) carry[m.thigh[s]] = m.hips;
    }
    const float spineZ = sk[m.spineChain.empty() ? m.hips : m.spineChain.front()].bindGlobal.pos.z;
    std::vector<BackSlice> out;
    for (float y = y0; y <= y1 + 1e-4f; y += step) {
        BackSlice          s{y, 1e9f, 0.0f, -1};
        std::map<int, int> votes;
        for (const SkinVertex& v : sk.BodySkin()) {
            if (std::abs(v.bind.y - y) > step * 0.5f || v.bind.z > spineZ) continue;
            int k = 0;
            for (int i = 1; i < 4; ++i) if (v.weight[i] > v.weight[k]) k = i;
            const auto it = carry.find(v.bone[k]);
            if (it == carry.end()) continue;
            ++votes[it->second];
            s.halfWide = std::max(s.halfWide, std::abs(v.bind.x));
            if (std::abs(v.bind.x) < 0.10f * scale) s.rear = std::min(s.rear, v.bind.z);
        }
        if (s.rear > 1e8f || votes.empty()) continue;
        s.bone = std::max_element(votes.begin(), votes.end(), [](const auto& a, const auto& b) { return a.second < b.second; })->first;
        out.push_back(s);
    }
    return out;
}

}  // namespace

// The trunk the worn bag is kept off: the sling's three capsules lying across the body, the
// shoulders, the neck, and the back as the skin has it.
void Character::SetupBagRig(const glm::vec3& half) {
    if (bagRig_.sk == sk_ && bagRig_.half == half) return;
    BagRig r;
    r.sk   = sk_;
    r.half = half;
    const Skeleton& sk = *sk_;
    const auto&     m  = sk.Map();
    if (m.chest < 0 || m.hips < 0 || m.head < 0 || m.upperArm[kLeft] < 0 || m.upperArm[kRight] < 0) return;
    auto            pos      = [&](int b) { return sk[b].bindGlobal.pos; };
    const float     scale    = sk.Height() / 1.8f;
    const int       spine0   = m.spineChain.size() >= 2 ? m.spineChain.front() : m.hips;
    const glm::vec3 neckBase = pos(m.neck >= 0 ? m.neck : m.head);
    const glm::vec3 hipMid   = (pos(m.thigh[kLeft]) + pos(m.thigh[kRight])) * 0.5f;
    const glm::vec3 pelC(0.0f, glm::mix(hipMid.y, pos(spine0).y, 0.45f), glm::mix(hipMid.z, pos(spine0).z, 0.5f));
    const float     pelR = 0.10f * scale, pelW = 0.34f * scale;
    const glm::vec3 spiC = (pos(spine0) + pos(m.chest)) * 0.5f + glm::vec3(0.0f, 0.0f, 0.01f * scale);
    const float     spiR = 0.095f * scale, spiW = 0.30f * scale;
    const glm::vec3 torC = (pos(m.chest) + neckBase) * 0.5f + glm::vec3(0.0f, -0.01f, 0.01f) * scale;
    const float     torR = 0.12f * scale, torW = 0.38f * scale;
    auto onBone = [&](int bone, const glm::vec3& a, const glm::vec3& b, float rad) {
        const Xform inv = sk[bone].bindGlobal.Inverse();
        return BoneCapsule{bone, inv.Apply(a), inv.Apply(b), rad};
    };
    auto across = [&](int bone, const glm::vec3& c, float w, float rad) {
        const glm::vec3 h(0.5f * w - rad, 0.0f, 0.0f);
        return onBone(bone, c - h, c + h, rad);
    };
    const float shR = 0.05f * scale;
    const int   clL = m.clavicle[kLeft] >= 0 ? m.clavicle[kLeft] : m.chest;
    const int   clR = m.clavicle[kRight] >= 0 ? m.clavicle[kRight] : m.chest;
    r.body = {across(m.hips, pelC, pelW, pelR), across(spine0, spiC, spiW, spiR), across(m.chest, torC, torW, torR),
              onBone(clL, neckBase + glm::vec3(0.025f, -0.035f, -0.01f) * scale, pos(m.upperArm[kLeft]) + glm::vec3(-0.01f, 0.02f, 0.0f) * scale, shR),
              onBone(clR, neckBase + glm::vec3(-0.025f, -0.035f, -0.01f) * scale, pos(m.upperArm[kRight]) + glm::vec3(0.01f, 0.02f, 0.0f) * scale, shR),
              onBone(m.neck >= 0 ? m.neck : m.head, neckBase, pos(m.head), 0.055f * scale)};
    // The back as the skin has it: capsules lying across it a few centimetres apart, each touching
    // the skin's rearmost there. (The trunk's capsules sit inside the skin: against them alone the
    // duffel sank 7 cm into the buttocks and tipped 37 degrees.)
    const float backR = 0.05f * scale;
    for (const BackSlice& s : BackOf(sk, hipMid.y - 0.16f * scale, neckBase.y - 0.04f * scale, 0.045f * scale, scale)) {
        const float w = std::max(s.halfWide * 0.8f - backR, 0.01f);
        r.body.push_back(onBone(s.bone, glm::vec3(-w, s.y, s.rear + backR), glm::vec3(w, s.y, s.rear + backR), backR));
    }
    bagRig_ = r;
}

int Character::WearBoneIndex(WearBone bone) const {
    if (!sk_) return -1;
    const auto& m = sk_->Map();
    switch (bone) {
        case WearBone::Hips: return m.hips;
        case WearBone::Spine: return !m.spineChain.empty() ? m.spineChain[m.spineChain.size() / 2] : m.chest;
        case WearBone::Chest: return m.chest;
        case WearBone::Neck: return m.neck >= 0 ? m.neck : m.head;
        case WearBone::ClavicleL: return m.clavicle[kLeft] >= 0 ? m.clavicle[kLeft] : m.chest;
        case WearBone::ClavicleR: return m.clavicle[kRight] >= 0 ? m.clavicle[kRight] : m.chest;
        case WearBone::UpperArmL: return m.upperArm[kLeft];
        case WearBone::UpperArmR: return m.upperArm[kRight];
        default: return m.chest;
    }
}

Xform Character::WearFrame(const Xform& world, WearBone bone) const {
    const int b = WearBoneIndex(bone);
    if (b < 0 || static_cast<size_t>(b) >= globals_.size()) return world;
    return world * globals_[static_cast<size_t>(b)] * (*sk_)[b].bindGlobal.Inverse();
}

Xform Character::WearFrame(WearBone bone) const { return WearFrame(World(), bone); }

// Laid out from the body when nobody has set it by hand: the bag across the back, its long side
// from flank to flank, its top a little under the shoulder blades, its side on the back. Its strap
// from the top of the left end up over the left shoulder, down across the chest, round the right
// flank under the arm to the right end (as the duffel's own strap runs). Each point of the strap
// is put on the skin: out along a line from inside the body until it is past it.
BagWear Character::DefaultWear(const glm::vec3& half) const {
    BagWear w;
    if (!sk_) return w;
    const Skeleton& sk = *sk_;
    const auto&     m  = sk.Map();
    if (m.chest < 0 || m.hips < 0 || m.head < 0 || m.upperArm[kLeft] < 0) return w;
    auto            pos      = [&](int b) { return sk[b].bindGlobal.pos; };
    const float     scale    = sk.Height() / 1.8f;
    const glm::vec3 neckBase = pos(m.neck >= 0 ? m.neck : m.head);
    const glm::vec3 torC     = (pos(m.chest) + neckBase) * 0.5f + glm::vec3(0.0f, -0.01f, 0.01f) * scale;
    const glm::vec3 hipMid   = (pos(m.thigh[kLeft]) + pos(m.thigh[kRight])) * 0.5f;
    const glm::vec3 shL      = glm::mix(neckBase + glm::vec3(0.025f, -0.035f, -0.01f) * scale, pos(m.upperArm[kLeft]) + glm::vec3(-0.01f, 0.02f, 0.0f) * scale, 0.5f);
    const float     top      = torC.y - 0.06f * scale;
    float           rear     = 1e9f;
    for (const BackSlice& s : BackOf(sk, top - 2.0f * half.y, top, 0.045f * scale, scale)) rear = std::min(rear, s.rear);
    if (rear > 1e8f) rear = torC.z - 0.15f * scale;
    w.bone = WearBone::Chest;
    w.pos  = glm::vec3(0.0f, top - half.y, rear - half.z - 0.005f);
    w.ends[0] = {half.x * 0.62f, half.y * 0.6f, half.z * 0.15f};
    w.ends[1] = {-half.x * 0.75f, -half.y * 0.1f, half.z * 0.4f};
    // On the skin: from `from` out along `dir` past the trunk's skin near that line and past the
    // capsules the bag is kept out of. (The skin kept is a sample, a vertex every few centimetres:
    // those within 4 cm of the line count, each as far out as it is plus a quarter of how far off
    // the line it lies, for the skin curving away between them. Arm and leg vertices left out: a
    // line along the flank met the hanging arm.)
    auto limb = [&](int b) {
        for (; b >= 0; b = sk[b].parent) {
            for (int side = 0; side < 2; ++side) {
                if (b == m.upperArm[side] || b == m.thigh[side]) return true;
            }
        }
        return false;
    };
    std::vector<char> onLimb(static_cast<size_t>(sk.Count()), 0);
    for (int b = 0; b < sk.Count(); ++b) onLimb[static_cast<size_t>(b)] = limb(b) ? 1 : 0;
    std::vector<se::RopeCapsule> caps;
    for (const BoneCapsule& c : bagRig_.body) {
        const Xform b = sk[c.bone].bindGlobal;
        caps.push_back({b.Apply(c.a), b.Apply(c.b), c.radius});
    }
    auto onSkin = [&](const glm::vec3& from, glm::vec3 dir) {
        dir            = glm::normalize(dir);
        float farthest = 0.0f;
        for (const SkinVertex& v : sk.BodySkin()) {
            int k = 0;
            for (int i = 1; i < 4; ++i) if (v.weight[i] > v.weight[k]) k = i;
            if (v.bone[k] < 0 || onLimb[static_cast<size_t>(v.bone[k])]) continue;
            const glm::vec3 d       = v.bind - from;
            const float     along   = glm::dot(d, dir);
            const float     lateral = glm::length(d - dir * along);
            if (along <= 0.0f || lateral > 0.04f * scale) continue;
            farthest = std::max(farthest, along + 0.25f * lateral);
        }
        for (float t = 0.0f; t < 0.4f * scale; t += 0.002f) {
            const glm::vec3 q = from + dir * t;
            for (const se::RopeCapsule& c : caps) {
                const glm::vec3 ab = c.b - c.a;
                const float     l2 = glm::dot(ab, ab);
                const float     u  = l2 > 1e-12f ? std::clamp(glm::dot(q - c.a, ab) / l2, 0.0f, 1.0f) : 0.0f;
                if (glm::distance(q, c.a + ab * u) < c.radius) farthest = std::max(farthest, t);
            }
        }
        return from + dir * (farthest + 0.5f * w.thickness + 0.003f);
    };
    const float s = scale;
    w.strap = {{WearBone::ClavicleL, onSkin(shL, {0.0f, 0.5f, -1.0f})},
               {WearBone::ClavicleL, onSkin(shL, {0.0f, 1.0f, 0.0f})},
               {WearBone::ClavicleL, onSkin(shL, {0.0f, 0.45f, 1.0f})},
               {WearBone::Chest, onSkin({0.06f * s, torC.y - 0.03f * s, torC.z}, {0.0f, 0.0f, 1.0f})},
               {WearBone::Chest, onSkin({-0.08f * s, torC.y - 0.12f * s, torC.z}, {0.0f, 0.0f, 1.0f})},
               {WearBone::Chest, onSkin({-0.06f * s, torC.y - 0.16f * s, torC.z - 0.02f * s}, {-1.0f, 0.0f, 0.7f})},
               {WearBone::Chest, onSkin({-0.04f * s, torC.y - 0.16f * s, torC.z - 0.04f * s}, {-1.0f, 0.0f, 0.0f})},
               {WearBone::Chest, onSkin({-0.04f * s, torC.y - 0.15f * s, torC.z - 0.06f * s}, {-1.0f, 0.0f, -0.8f})}};
    (void)hipMid;
    return w;
}

namespace {

// Through `p` smoothly (centripetal Catmull-Rom, `steps` pieces between each two), the first and
// last pieces straight.
std::vector<glm::vec3> Smooth(const std::vector<glm::vec3>& p, int steps) {
    const int n = static_cast<int>(p.size());
    if (n < 4) return p;
    std::vector<glm::vec3> out = {p[0]};
    for (int i = 1; i + 2 < n; ++i) {
        const glm::vec3 &a = p[static_cast<size_t>(i - 1)], &b = p[static_cast<size_t>(i)], &c = p[static_cast<size_t>(i + 1)], &d = p[static_cast<size_t>(i + 2)];
        auto            knot = [](const glm::vec3& u, const glm::vec3& v) { return std::max(std::sqrt(glm::distance(u, v)), 1e-4f); };
        const float     t0 = 0.0f, t1 = t0 + knot(a, b), t2 = t1 + knot(b, c), t3 = t2 + knot(c, d);
        out.push_back(b);
        for (int k = 1; k < steps; ++k) {
            const float     t  = t1 + (t2 - t1) * static_cast<float>(k) / static_cast<float>(steps);
            const glm::vec3 A1 = (t1 - t) / (t1 - t0) * a + (t - t0) / (t1 - t0) * b;
            const glm::vec3 A2 = (t2 - t) / (t2 - t1) * b + (t - t1) / (t2 - t1) * c;
            const glm::vec3 A3 = (t3 - t) / (t3 - t2) * c + (t - t2) / (t3 - t2) * d;
            const glm::vec3 B1 = (t2 - t) / (t2 - t0) * A1 + (t - t0) / (t2 - t0) * A2;
            const glm::vec3 B2 = (t3 - t) / (t3 - t1) * A2 + (t - t1) / (t3 - t1) * A3;
            out.push_back((t2 - t) / (t2 - t1) * B1 + (t - t1) / (t2 - t1) * B2);
        }
    }
    out.push_back(p[static_cast<size_t>(n - 2)]);
    out.push_back(p[static_cast<size_t>(n - 1)]);
    return out;
}

// The twist of each point of Smooth(p, steps)'s line: from point to point in a straight line.
std::vector<float> SmoothTwist(const std::vector<float>& tw, int steps) {
    const int n = static_cast<int>(tw.size());
    if (n < 4) return tw;
    std::vector<float> out = {tw[0]};
    for (int i = 1; i + 2 < n; ++i) {
        for (int k = 0; k < steps; ++k) out.push_back(tw[static_cast<size_t>(i)] + (tw[static_cast<size_t>(i + 1)] - tw[static_cast<size_t>(i)]) * static_cast<float>(k) / static_cast<float>(steps));
    }
    out.push_back(tw[static_cast<size_t>(n - 2)]);
    out.push_back(tw[static_cast<size_t>(n - 1)]);
    return out;
}

}  // namespace

void Character::RefreshWornBag() {
    if (wornBag_ >= 0) StepWornBag(1.0f / 60.0f, World());
}

bool Character::WearBag(int prop) {
    if (!host_ || prop < 0 || prop >= static_cast<int>(host_->Props().size()) || wornBag_ >= 0) return false;
    const Prop& p = host_->Props()[static_cast<size_t>(prop)];
    if (p.def.bag <= 0 || p.heldBy >= 0 || p.body < 0) return false;
    GrabProp(prop);
    return wornBag_ == prop;
}

std::vector<se::RopeCapsule> Character::BagBody(const Xform& world) const {
    std::vector<se::RopeCapsule> out;
    for (const BoneCapsule& c : bagRig_.body) {
        const Xform b = world * globals_[static_cast<size_t>(c.bone)];
        out.push_back({b.Apply(c.a), b.Apply(c.b), c.radius});
    }
    return out;
}

void Character::StepWornBag(float dt, const Xform& world) {
    if (wornBag_ < 0 || !host_) return;
    Prop& p = host_->Props()[static_cast<size_t>(wornBag_)];
    SetupBagRig(p.def.shape.half);
    if (!bagRig_.sk) return;
    BagWears::Entry& entry = BagWears::Get(p.def.model);
    if (!entry.has) {
        entry.wear = DefaultWear(p.def.shape.half);
        entry.has  = true;
        ++entry.version;
    }
    const BagWear& wear  = entry.wear;
    const Xform    frame = WearFrame(world, wear.bone);
    const Xform    lie   = frame * Xform{wear.pos, wear.Turn()};
    auto&          phys  = host_->Physics();
    bagOn_ += dt;
    // Put on: led from where it was to its place over a moment, then let go to swing.
    const float k    = SmoothStep01(bagOn_ / 0.35f);
    const Xform goal = XformLerp(p.attachFrom, lie, k);
    if (!p.soft) {
        phys.MoveKinematic(p.body, goal);
        bagFrameWas_  = frame;
        bagFrameSeen_ = true;
        return;
    }
    SoftBag& bag = *p.soft;
    if (!bagFrameSeen_ || !bag.Ready()) {
        SoftBagDesc d = bag.Desc();
        d.sewn[0]     = wear.ends[0];
        d.sewn[1]     = wear.ends[1];
        bag.Setup(d);
        bag.Lay(p.attachFrom);
        bagFrameWas_ = frame;
    }
    SoftBagHold hold;
    if (wear.collide) hold.body = BagBody(world);
    hold.floorY   = world.pos.y - 0.05f;
    hold.moved    = frame.ToMat4() * bagFrameWas_.Inverse().ToMat4();
    hold.follow   = wear.follow;
    hold.spring   = wear.spring;
    hold.damping  = wear.damping;
    hold.friction = !entry.still;
    hold.still    = entry.still;
    bag.Follow(dt, hold, goal, 1.0f - k);
    bagFrameWas_  = frame;
    bagFrameSeen_ = true;
    phys.MoveKinematic(p.body, bag.Pose());
    // The strap: fixed on the body, taut to the bag (not simulated while worn).
    std::vector<glm::vec3> line = {bag.Deformed(wear.ends[0])};
    std::vector<float>     twist = {wear.endTwist[0]};
    for (const WearPoint& q : wear.strap) line.push_back(WearFrame(world, q.bone).Apply(q.pos)), twist.push_back(q.twist);
    line.push_back(bag.Deformed(wear.ends[1]));
    twist.push_back(wear.endTwist[1]);
    line  = Smooth(line, 5);
    twist = SmoothTwist(twist, 5);
    float len = 0.0f;
    for (size_t i = 1; i < line.size(); ++i) len += glm::distance(line[i - 1], line[i]);
    bag.SetStrap(wear.ends, len);
    bag.SetWornStrap(line, twist);
}

}  // namespace loco
