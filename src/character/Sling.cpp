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

void Sling::Setup(const Skeleton& sk, const std::vector<glm::vec3>& shape, const std::vector<Xform>& standing) {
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
        // The last 0.12 rad of it the strap goes tight by degrees (a hard stop there knocked the gun
        // back 4 to 6 degrees in a tick at a sprint).
        d.lieHz      = 2.0f;
        d.outMax     = 0.30f;
        d.outSoft    = 0.12f;
        // (To the side: at 2 Hz a sprint's sway, at 1.5 Hz, was near enough to swing it to its stops.)
        d.sideHz     = 2.8f;
        d.gravity    = 0.35f;
        d.damping    = 6.0f;
        d.turnFollow = 0.97f;
        // (The swivel's give was at its 2 cm stop at every step of a walk: stiffer, it bounces a
        // few millimetres walking, a centimetre or so running.)
        d.giveHz     = 4.5f;
        d.giveRatio  = 0.5f;
        d.giveMost   = 0.015f;
        // The right thigh and the hips, swinging back as the body walks, knock its lower half.
        d.knock     = {onBone(m.thigh[kRight], pos(m.thigh[kRight]), pos(m.calf[kRight]), 0.075f * scale), across(m.hips, pelC, pelW, pelR)};
        d.knockAt   = {glm::vec3(0.0f, 0.02f, 0.40f), glm::vec3(0.0f, 0.0f, 0.15f)};
        // On the skin of the back and the hips as skinned, its side (+x) to them. Its lie is
        // fitted to it standing: laid by the ragdoll's capsules alone, it was 3 cm into a thicker
        // body. (Fitted at the bind pose, 3 cm off the back of one that stands with its lower
        // back further forward.)
        d.shape     = shape;
        d.shapeIn   = glm::vec3(1.0f, 0.0f, 0.0f);
        d.skinBones = {m.hips, m.chest};
        d.skinBones.insert(d.skinBones.end(), m.spineChain.begin(), m.spineChain.end());
        for (int s = 0; s < 2; ++s)
            if (m.clavicle[s] >= 0) d.skinBones.push_back(m.clavicle[s]);
        d.fitPose   = standing;
        swing_.Setup(sk, d);
        if (swing_.RestInto() > -1.0f) {
            // (4 mm more: breathing standing still, the back touched it and swung it out.)
            const float out = std::clamp(swing_.RestInto() + 0.004f, -0.02f, 0.08f);
            restBind_.pos -= restBind_.rot * glm::vec3(out, 0.0f, 0.0f);
            d.restBind = restBind_;
            swing_.Setup(sk, d);
        }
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
    // Where the strap comes onto the body from the stock, and where it leaves it for the front
    // swivel (behind the right of the pelvis): between those and the swivels it goes straight.
    const glm::vec3 ontoBody = path_[1], offBody = path_[path_.size() - 2];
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
        rearLeave_ = frontLeave_ = 0;
        for (size_t i = 1; i + 1 < path_.size(); ++i) {
            if (glm::distance(path_[i], ontoBody) < glm::distance(path_[rearLeave_], ontoBody)) rearLeave_ = i;
            if (glm::distance(path_[i], offBody) < glm::distance(path_[frontLeave_], offBody)) frontLeave_ = i;
        }
        if (frontLeave_ <= rearLeave_) rearLeave_ = 1, frontLeave_ = path_.size() - 2;
    }
    // Each point of the path carried by the chest, like the gun. (Carried by the bone of what it
    // lies on, the bit by the front swivel went with the pelvis and parted from the gun hanging
    // from the chest: crouched, a piece there was four times its length.)
    pathBone_.assign(path_.size(), m.chest);
    pathLocal_.assign(path_.size(), glm::vec3(0.0f));
    // ... and round the hips by the hips, eased from the one to the other up the spine: held to
    // the chest's frame there, the pelvis twisting under it as the body jogs pushed the strap off
    // its place against its leash, 41% over its length.
    hipsBone_ = m.hips;
    pathHips_.assign(path_.size(), glm::vec3(0.0f));
    pathHipsW_.assign(path_.size(), 0.0f);
    for (size_t i = 0; i < path_.size(); ++i) {
        pathHips_[i]  = sk[m.hips].bindGlobal.Inverse().Apply(path_[i]);
        pathHipsW_[i] = SmoothStep01((spiC.y - path_[i].y) / std::max(spiC.y - pelC.y, 1e-3f));
    }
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
        if (b < 0 || b >= static_cast<int>(globals.size())) return F.Apply(path_[i]);
        const glm::vec3 byChest = (world * globals[static_cast<size_t>(b)]).Apply(pathLocal_[i]);
        if (i >= pathHipsW_.size() || pathHipsW_[i] <= 0.0f || hipsBone_ < 0 || hipsBone_ >= static_cast<int>(globals.size())) return byChest;
        return glm::mix(byChest, (world * globals[static_cast<size_t>(hipsBone_)]).Apply(pathHips_[i]), pathHipsW_[i]);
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
    rope_.Pin(0, r0);
    rope_.Pin(n - 1, f0);
    // Worn: leashed to its path on the body, and straight off it to the gun. Off the body it
    // is let go at once: leashed while the gun went from the back to the hands, the strap's end
    // went with the gun and the rest stayed, stretched to three times its length.
    // The gun in the hands, the strap stays over the shoulder (it is what holds it there) and the
    // rest slides free. (Let go everywhere, it slid off the shoulder and hung to the knees.)
    // Off the body, between where it leaves it and the swivels, the strap goes straight to the gun
    // as it is now, and its points are leashed along the whole way at even steps. (Leashed to the
    // path worn at rest, which goes round the back of the pelvis to the front swivel, the strap
    // there was longer than the way to the gun swung in, and hung below both in a loop to the
    // thigh; let loose there over 0.3 m, it hung so standing as much as running.)
    rope_.ClearTethers();
    places_.assign(static_cast<size_t>(n), glm::vec3(0.0f));
    route_ = 0.0f;
    {
        if (worn && on > 0.01f) {
            std::vector<glm::vec3> way{r0};
            for (size_t k = rearLeave_; k <= frontLeave_; ++k) way.push_back(onBody(k));
            way.push_back(f0);
            std::vector<float> at(way.size(), 0.0f);
            for (size_t k = 1; k < way.size(); ++k) at[k] = at[k - 1] + glm::distance(way[k - 1], way[k]);
            route_            = at.back();
            const float onto  = at[1], off = at[way.size() - 2];  // where on the way the body begins and ends
            size_t      k     = 1;
            for (int i = 1; i + 1 < n; ++i) {
                const float want = route_ * static_cast<float>(i) / static_cast<float>(n - 1);
                while (k + 1 < way.size() && at[k] < want) ++k;
                const float     span  = at[k] - at[k - 1];
                const glm::vec3 place = glm::mix(way[k - 1], way[k], span > 1e-6f ? std::clamp((want - at[k - 1]) / span, 0.0f, 1.0f) : 0.0f);
                places_[static_cast<size_t>(i)] = place;
                // (Off the body, a little looser: nothing under it there.)
                const float leash = want < onto || want > off ? 0.05f : 0.035f;
                rope_.Tether(i, place, glm::mix(0.6f, leash, on));
            }
        }
        // Over the shoulder wherever along it the strap is, sliding through (a hook on the rope).
        // (Held there by one of its own points, the bit from the stock to the shoulder could not
        // reach the gun brought round in front: it was stretched to 1.6 times its length.)
        rope_.ClearHooks();
        if (!worn) rope_.Hook(top, 0.03f);
    }
    // The gun in the hands, the strap is taken in (a sling's quick adjuster) to what goes from the
    // stock over the shoulder to the front swivel, with some slack; on the back it is let out
    // again, quicker. (Let out its whole length in the hands, its loop hung to the knees.)
    {
        // On its way between the back and the hands it is let out first, a fifth over its worn
        // length: the gun goes round the long way, over the shoulder, the strap round the body
        // 1.6 to 1.7 m against its 1.33. (Let out only as it was pulled, it was a tick late and
        // stretched 41% for three ticks.)
        // Worn, it is snug whatever the gun does: as long as the way from the stock round the body
        // to the front swivel, the gun's swing taking it out and in. (Kept to its worn length, let
        // out as the swing pulled it and taken in slower, it had 6 to 24% slack running, and that
        // hung in a loop by the front swivel, to the thigh.)
        // (With the little give a strap has: it rests on the body a few centimetres off the places
        // it is leashed to. Kept to the way itself, it was stretched 6% by that alone.)
        const float route = route_ > 0.0f ? route_ : wornLength_;
        const float want  = worn ? std::clamp(route * 1.02f, 0.6f, wornLength_ * 1.35f)
                           : onTheWay ? wornLength_ * 1.2f
                                      : std::clamp((glm::distance(r0, top) + glm::distance(top, f0)) * 1.15f, 0.6f, wornLength_);
        const float rate   = want > length_ || worn ? 3.0f : 0.8f;  // m/s: let out freely, taken in by a hand (or by the gun's weight)
        const float before = length_;                                 // what the strap was last stepped at
        length_ += std::clamp(want - length_, -rate * dt, rate * dt);
        // Pulled tight, the strap slips through its adjuster: the gun is moved by the animation and
        // cannot be held back by it. (Kept to its length, the stretch went into a few pieces: 55%
        // going round the trunk as the gun was put back, 15% at a jump's landing.) Up to a third
        // over its worn length (what a sling's adjuster lets out), taken back in at the rate above
        // once the pull is gone.
        // (Against what it was stepped at, not what it is taken in to now: taken in 5 cm in a tick,
        // the strap lying at its old length read as pulled 3%, and was let straight back out: worn,
        // it stayed 30% over its length.)
        const float pulled = rope_.Length();
        if (pulled > before * 1.02f) length_ = std::max(length_, std::min(pulled, wornLength_ * 1.35f));
        rope_.SetLength(length_);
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
    // How far the worn strap is off its path on the body (what shows as a loop hanging off it).
    offPath_ = 0.0f, offPathAt_ = -1;
    if (worn && on > 0.99f)
        for (int i = 1; i + 1 < n; ++i)
            if (const float d = glm::distance(rope_.Points()[static_cast<size_t>(i)], places_[static_cast<size_t>(i)]); d > offPath_) offPath_ = d, offPathAt_ = i;
}

}  // namespace loco
