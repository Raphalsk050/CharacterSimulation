#include "character/Sling.h"

#include <algorithm>
#include <cmath>

namespace loco {

namespace {

// The swing's tuning is the pendulum's (Pendulum.h): the gun (3.4 kg) hangs from its rear
// swivel some 0.3 m above its centre of mass, on its own a pendulum of about 0.9 Hz; the strap
// pulls it back to its lie a little faster than gravity alone would and loses most of a swing in
// a couple of periods (canvas on cloth).
constexpr float kHalfWidth = 0.028f;  // the gun's half thickness (off the back, off a leg)

}  // namespace

void Sling::Setup(const Skeleton& sk) {
    sk_    = &sk;
    ready_ = false;
    rope_  = se::Rope{};
    const auto& m = sk.Map();
    if (m.chest < 0 || m.hips < 0 || m.head < 0 || m.upperArm[kLeft] < 0 || m.upperArm[kRight] < 0 || m.lowerArm[kLeft] < 0 || m.lowerArm[kRight] < 0 ||
        m.hand[kLeft] < 0 || m.hand[kRight] < 0 || m.thigh[kRight] < 0 || m.calf[kRight] < 0 || m.thigh[kLeft] < 0)
        return;
    auto            pos      = [&](int b) { return sk[b].bindGlobal.pos; };
    const float     scale    = sk.Height() / 1.8f;
    const int       spine0   = m.spineChain.size() >= 2 ? m.spineChain.front() : m.hips;
    const glm::vec3 neckBase = pos(m.neck >= 0 ? m.neck : m.head);
    const glm::vec3 hipMid   = (pos(m.thigh[kLeft]) + pos(m.thigh[kRight])) * 0.5f;

    // The trunk as the ragdoll has it (Ragdoll::Build): three capsules lying across the body.
    const glm::vec3 pelC(0.0f, glm::mix(hipMid.y, pos(spine0).y, 0.45f), glm::mix(hipMid.z, pos(spine0).z, 0.5f));
    const float     pelR = 0.10f * scale, pelW = 0.34f * scale;
    const glm::vec3 spiC = (pos(spine0) + pos(m.chest)) * 0.5f + glm::vec3(0.0f, 0.0f, 0.01f * scale);
    const float     spiR = 0.095f * scale, spiW = 0.30f * scale;
    const glm::vec3 torC = (pos(m.chest) + neckBase) * 0.5f + glm::vec3(0.0f, -0.01f, 0.01f) * scale;
    const float     torR = 0.12f * scale, torW = 0.38f * scale;
    auto onBone = [&](int bone, const glm::vec3& a, const glm::vec3& b, float r) {
        const Xform inv = sk[bone].bindGlobal.Inverse();
        return BoneCapsule{bone, inv.Apply(a), inv.Apply(b), r};
    };
    auto across = [&](int bone, const glm::vec3& c, float w, float r) {
        const glm::vec3 half(0.5f * w - r, 0.0f, 0.0f);
        return onBone(bone, c - half, c + half, r);
    };
    // The left shoulder from the neck out to the top of the arm, and the neck: the strap lies on
    // the one and is kept off the other.
    const glm::vec3 shIn  = neckBase + glm::vec3(0.025f, -0.035f, -0.01f) * scale;
    const glm::vec3 shOut = pos(m.upperArm[kLeft]) + glm::vec3(-0.01f, 0.02f, 0.0f) * scale;
    const float     shR   = 0.05f * scale;
    const int       shBone = m.clavicle[kLeft] >= 0 ? m.clavicle[kLeft] : m.chest;
    trunk_ = {across(m.hips, pelC, pelW, pelR), across(spine0, spiC, spiW, spiR), across(m.chest, torC, torW, torR), onBone(shBone, shIn, shOut, shR),
              onBone(m.neck >= 0 ? m.neck : m.head, neckBase, pos(m.head), 0.055f * scale)};
    {
        // The right shoulder too (the strap goes round the neck with the gun in the hands).
        const glm::vec3 inR  = neckBase + glm::vec3(-0.025f, -0.035f, -0.01f) * scale;
        const glm::vec3 outR = pos(m.upperArm[kRight]) + glm::vec3(0.01f, 0.02f, 0.0f) * scale;
        trunk_.push_back(onBone(m.clavicle[kRight] >= 0 ? m.clavicle[kRight] : m.chest, inR, outR, shR));
    }
    arms_.clear();
    for (int s = 0; s < 2; ++s) {
        arms_.push_back(onBone(m.upperArm[s], pos(m.upperArm[s]), pos(m.lowerArm[s]), 0.05f * scale));
        arms_.push_back(onBone(m.lowerArm[s], pos(m.lowerArm[s]), pos(m.hand[s]), 0.04f * scale));
    }

    // The gun's lie: its side flat on the back, right of the spine, from behind the shoulder blade
    // (off the upper trunk) down past the hips (off the lower), the muzzle swung a little out.
    const float     x   = -0.115f * scale;
    const glm::vec3 top(x, torC.y, torC.z - torR - kHalfWidth);
    const glm::vec3 bot(x, pelC.y, pelC.z - pelR - kHalfWidth);
    glm::vec3       zr = SafeNormalize(bot - top, -kUp);
    zr                 = glm::angleAxis(Radians(-7.0f), kFwd) * zr;
    const glm::vec3 yr = SafeNormalize(kRightDir - zr * glm::dot(kRightDir, zr), kRightDir);
    const glm::vec3 xr = glm::cross(yr, zr);
    const glm::quat rot = glm::normalize(glm::quat_cast(glm::mat3(xr, yr, zr)));
    // The butt a little above the shoulder blade's middle: along the line from `top`.
    const float     buttZ  = -0.41f;
    const float     sButt  = std::abs(zr.y) > 0.2f ? (0.07f * scale) / zr.y : 0.0f;  // (zr.y < 0: above `top`)
    const glm::vec3 origin = top + zr * (sButt - buttZ);
    restBind_              = {origin, rot};
    {
        PendulumDesc d;
        d.bone      = m.chest;
        d.restBind  = restBind_;
        d.pivot     = RearSwivel();
        d.centre    = CentreOfMass();
        d.away      = -kFwd;
        d.halfWidth = kHalfWidth;
        // Worn snug, the strap round the body holds the gun to the back: it feels a third of the
        // trunk's lean (left to gravity alone it hung off a back leaning into a run: 0.5 rad out
        // at a jog), turns with nearly all of the trunk's turn (with a fifth of a sprint's twist
        // left behind it swung to its stops at every stride), and is held from the side more than
        // off the back (the strap runs across it). Gun on cloth: most of a swing gone in one.
        // Off the back, the strap from the front swivel round the hip goes tight within some 17
        // degrees: a body setting off at a run (8 m/s2) swung it 0.42 rad out with 0.55 allowed.
        d.lieHz      = 1.6f;
        d.outMax     = 0.30f;
        // (To the side: at 2 Hz a sprint's sway, at 1.5 Hz, was near enough to swing it to its stops.)
        d.sideHz     = 2.8f;
        d.gravity    = 0.35f;
        d.damping    = 5.0f;
        d.turnFollow = 0.97f;
        // (The swivel's give was at its 2 cm stop at every step of a walk: stiffer, it bounces a
        // few millimetres walking, a centimetre or so running.)
        d.giveHz     = 4.5f;
        d.giveRatio  = 0.5f;
        d.giveMost   = 0.015f;
        // The right thigh and the hips, swinging back as the body walks, knock its lower half.
        d.knock     = {onBone(m.thigh[kRight], pos(m.thigh[kRight]), pos(m.calf[kRight]), 0.075f * scale), across(m.hips, pelC, pelW, pelR)};
        d.knockAt   = {glm::vec3(0.0f, 0.02f, 0.40f), glm::vec3(0.0f, 0.0f, 0.15f)};
        swing_.Setup(sk, d);
    }

    // The strap worn: from the stock up across the back, over the left shoulder, down across the
    // chest to the right hip, round the flank to the front swivel.
    const glm::vec3 sr = restBind_.Apply(RearSwivel()), sf = restBind_.Apply(FrontSwivel());
    const glm::vec3 sh = glm::mix(shIn, shOut, 0.5f);
    const glm::vec3 shTop = sh + glm::vec3(0.0f, shR, 0.0f);
    const float     t  = 0.008f;
    path_ = {sr,
             glm::vec3(0.02f * scale, torC.y + 0.06f * scale, torC.z - torR - t),
             sh + glm::vec3(0.0f, shR * 0.55f, -shR * 0.85f),
             sh + glm::vec3(0.0f, shR + t, 0.0f),
             sh + glm::vec3(0.0f, shR * 0.45f, shR * 0.9f),
             glm::vec3(0.05f * scale, torC.y, torC.z + torR + t),
             glm::vec3(-0.06f * scale, spiC.y, spiC.z + spiR + t),
             glm::vec3(-0.13f * scale, pelC.y + 0.04f * scale, pelC.z + pelR * 0.8f + t),
             glm::vec3(-(0.5f * pelW + t), pelC.y + 0.03f * scale, pelC.z),
             glm::vec3(-0.14f * scale, pelC.y, pelC.z - pelR - t),
             sf};
    // Laid on the body as it is: the path taken at short even steps, each step put out of the
    // trunk's capsules (the strap's thickness off them). (Drawn point to point, its chords cut
    // through the shoulder and the strap there was held in it by its leash: a piece 21% over its
    // length standing still.)
    {
        std::vector<se::RopeCapsule> bind;
        for (const BoneCapsule& b : trunk_) bind.push_back({sk[b.bone].bindGlobal.Apply(b.a), sk[b.bone].bindGlobal.Apply(b.b), b.radius});
        std::vector<float> at(path_.size(), 0.0f);
        for (size_t i = 1; i < path_.size(); ++i) at[i] = at[i - 1] + glm::distance(path_[i - 1], path_[i]);
        constexpr int          kSteps = 48;
        std::vector<glm::vec3> dense;
        size_t                 k = 1;
        for (int i = 0; i <= kSteps; ++i) {
            const float want = at.back() * static_cast<float>(i) / static_cast<float>(kSteps);
            while (k + 1 < path_.size() && at[k] < want) ++k;
            const float span = at[k] - at[k - 1];
            glm::vec3   p    = glm::mix(path_[k - 1], path_[k], span > 1e-6f ? std::clamp((want - at[k - 1]) / span, 0.0f, 1.0f) : 0.0f);
            if (i > 0 && i < kSteps) {
                for (int pass = 0; pass < 4; ++pass)
                    for (const se::RopeCapsule& c : bind) {
                        const glm::vec3 ab = c.b - c.a;
                        const float     l2 = glm::dot(ab, ab);
                        const glm::vec3 on = l2 > 1e-12f ? c.a + ab * std::clamp(glm::dot(p - c.a, ab) / l2, 0.0f, 1.0f) : c.a;
                        const float     d  = glm::distance(p, on);
                        if (d < c.radius + t && d > 1e-6f) p = on + (p - on) * ((c.radius + t) / d);
                    }
            }
            dense.push_back(p);
        }
        path_ = dense;
    }
    // Each point of the path carried by the chest, like the gun. (Carried by the bone of what it
    // lies on, the bit by the front swivel went with the pelvis and parted from the gun hanging
    // from the chest: crouched, a piece there was four times its length.)
    pathBone_.assign(path_.size(), m.chest);
    pathLocal_.assign(path_.size(), glm::vec3(0.0f));
    pathAt_.assign(path_.size(), 0.0f);
    for (size_t i = 0; i < path_.size(); ++i) {
        pathLocal_[i] = sk[pathBone_[i]].bindGlobal.Inverse().Apply(path_[i]);
        if (i > 0) pathAt_[i] = pathAt_[i - 1] + glm::distance(path_[i - 1], path_[i]);
    }
    const float len = pathAt_.back();
    shoulderBone_   = shBone;
    shoulderTop_    = sk[shBone].bindGlobal.Inverse().Apply(shTop + glm::vec3(0.0f, t, 0.0f));
    wornLength_     = len * 1.03f;  // snug, with the little give a strap has
    length_         = wornLength_;
    ready_      = true;
}

Xform Sling::Trunk(const Xform& world, const std::vector<Xform>& globals) const { return swing_.Frame(world, globals); }

void Sling::Swing(float dt, const Xform& world, const std::vector<Xform>& globals, bool hung, bool hold) {
    if (ready_) swing_.Step(dt, world, globals, hung, hold);
}

Xform Sling::Hung(const Xform& world, const std::vector<Xform>& globals) const { return swing_.Hung(world, globals); }

std::vector<se::RopeCapsule> Sling::Capsules(const Xform& world, const std::vector<Xform>& globals, float arms) const {
    std::vector<se::RopeCapsule> out;
    auto add = [&](const std::vector<BoneCapsule>& list, float size) {
        for (const BoneCapsule& b : list) {
            if (b.bone < 0 || b.bone >= static_cast<int>(globals.size())) continue;
            const Xform bw = world * globals[static_cast<size_t>(b.bone)];
            out.push_back({bw.Apply(b.a), bw.Apply(b.b), b.radius * size});
        }
    };
    add(trunk_, 1.0f);
    if (arms > 0.01f) add(arms_, arms);
    return out;
}

void Sling::Strap(float dt, const Xform& world, const std::vector<Xform>& globals, const Xform& gun, bool worn, bool onTheWay, float floorY) {
    if (!ready_ || !(dt > 0.0f)) return;
    const Xform     F  = Trunk(world, globals);
    const glm::vec3 r0 = gun.Apply(RearSwivel()), f0 = gun.Apply(FrontSwivel());
    if (!std::isfinite(F.pos.x + F.pos.y + F.pos.z + r0.x + r0.y + r0.z + f0.x + f0.y + f0.z)) return;
    constexpr int kPoints = 26;
    // A point of the strap's path on the body as it is now.
    auto onBody = [&](size_t i) {
        const int b = pathBone_[i];
        return b >= 0 && b < static_cast<int>(globals.size()) ? (world * globals[static_cast<size_t>(b)]).Apply(pathLocal_[i]) : F.Apply(path_[i]);
    };
    if (!rope_.Ready()) {
        se::RopeSettings s;
        s.points     = kPoints;
        s.length     = wornLength_;
        s.thickness  = 0.004f;
        s.substeps   = 4;
        s.iterations = 8;
        s.damping    = 3.0f;
        s.friction   = 0.6f;
        s.maxFold    = 160.0f;
        s.maxSpeed   = 15.0f;
        // Put on the body as the gun is taken, wherever the gun is.
        std::vector<glm::vec3> path;
        for (size_t i = 0; i < path_.size(); ++i) path.push_back(onBody(i));
        path.front() = r0, path.back() = f0;
        rope_.Init(s, path);
        length_ = wornLength_;
        strapTrunkWas_ = F;
        worn_          = worn ? 1.0f : 0.0f;
    }
    // Carried with the trunk (all of it worn; a hanging strap lags a little), or along with a jump.
    {
        const Xform delta = F * strapTrunkWas_.Inverse();
        if (glm::distance(F.pos, strapTrunkWas_.pos) > 1.0f) rope_.Teleport(delta.ToMat4());
        else rope_.Carry(delta.ToMat4(), glm::mix(0.85f, 1.0f, worn_));
        strapTrunkWas_ = F;
    }
    worn_          = std::clamp(worn_ + (worn ? dt : -dt) / 0.3f, 0.0f, 1.0f);
    const float on = SmoothStep01(worn_);
    const int       n   = rope_.Count();
    const glm::vec3 top = shoulderBone_ >= 0 && shoulderBone_ < static_cast<int>(globals.size()) ? (world * globals[static_cast<size_t>(shoulderBone_)]).Apply(shoulderTop_) : F.pos;
    // The gun in the hands, the strap is taken in (a sling's quick adjuster) to what goes from the
    // stock over the shoulder to the front swivel, with some slack; on the back it is let out
    // again, quicker. (Let out its whole length in the hands, its loop hung to the knees.)
    {
        // On its way between the back and the hands it is let out first, a fifth over its worn
        // length: the gun goes round the long way, over the shoulder, the strap round the body
        // 1.6 to 1.7 m against its 1.33. (Let out only as it was pulled, it was a tick late and
        // stretched 41% for three ticks.)
        const float want = worn ? wornLength_ : onTheWay ? wornLength_ * 1.2f : std::clamp((glm::distance(r0, top) + glm::distance(top, f0)) * 1.15f, 0.6f, wornLength_);
        const float rate = want > length_ ? 3.0f : 0.8f;  // m/s: let out freely, taken in by a hand
        length_ += std::clamp(want - length_, -rate * dt, rate * dt);
        // Pulled tight, the strap slips through its adjuster: the gun is moved by the animation and
        // cannot be held back by it. (Kept to its length, the stretch went into a few pieces: 55%
        // going round the trunk as the gun was put back, 15% at a jump's landing.) Up to a third
        // over its worn length (what a sling's adjuster lets out), taken back in at the rate above
        // once the pull is gone.
        const float pulled = rope_.Length();
        if (pulled > length_ * 1.02f) length_ = std::min(pulled, wornLength_ * 1.35f);
        rope_.SetLength(length_);
    }
    rope_.Pin(0, r0);
    rope_.Pin(n - 1, f0);
    // Worn: leashed to its path on the body (loosely near the gun, which swings). Off the body it
    // is let go at once: leashed while the gun went from the back to the hands, the strap's end
    // went with the gun and the rest stayed, stretched to three times its length.
    // The gun in the hands, the strap stays over the shoulder (it is what holds it there) and the
    // rest slides free. (Let go everywhere, it slid off the shoulder and hung to the knees.)
    // Near the front swivel the leash is looser over more of the strap than at the stock: that
    // end goes round the flank and lifts off it as the gun swings out (loose over five pieces,
    // then eight, the first leashed piece was stretched 17% at a sprint).
    rope_.ClearTethers();
    {
        const std::vector<float>& at = pathAt_;
        size_t                    k  = 1;
        for (int i = 1; i + 1 < n && worn && on > 0.01f; ++i) {
            const float along = static_cast<float>(i) / static_cast<float>(n - 1);
            const float want  = at.back() * along;
            while (k + 1 < path_.size() && at[k] < want) ++k;
            const float     span  = at[k] - at[k - 1];
            const float     u     = span > 1e-6f ? std::clamp((want - at[k - 1]) / span, 0.0f, 1.0f) : 0.0f;
            const glm::vec3 place = glm::mix(onBody(k - 1), onBody(k), u);
            {
                const float rear  = 0.25f * std::max(0.0f, 1.0f - static_cast<float>(i) / 5.0f);
                const float front = 0.35f * std::max(0.0f, 1.0f - static_cast<float>(n - 1 - i) / 12.0f);
                rope_.Tether(i, place, glm::mix(0.6f, 0.035f + std::max(rear, front), on));
            }
        }
        // Over the shoulder wherever along it the strap is, sliding through (a hook on the rope).
        // (Held there by one of its own points, the bit from the stock to the shoulder could not
        // reach the gun brought round in front: it was stretched to 1.6 times its length.)
        rope_.ClearHooks();
        if (!worn) rope_.Hook(top, 0.03f);
    }
    rope_.SetFloor(floorY);
    // The arms keep the strap off them only with the gun held still in the hands: on its way the
    // arms go through it. (Lying over an arm swung round with the gun, the strap was dragged by
    // it, held at the shoulder and at the gun: 38% over its length where it went over the elbow.)
    // After, they grow back out over a quarter second, the strap pushed off them as they do, not
    // all at once.
    armsOn_ = !worn && !onTheWay ? std::min(1.0f, armsOn_ + dt / 0.25f) : 0.0f;
    body_   = Capsules(world, globals, armsOn_);
    rope_.Step(dt, body_);
    strapOn_ = true;
}

}  // namespace loco
