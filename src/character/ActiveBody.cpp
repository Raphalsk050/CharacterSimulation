#include "character/ActiveBody.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include "anim/IK.h"
#include <cstring>

namespace loco {

namespace {

const glm::vec3 kX{1.0f, 0.0f, 0.0f};
constexpr int   kGroundMask = Layer::Static | Layer::Prop | Layer::Vehicle;

struct V2 {
    float x, z;
};
float Cross(const V2& o, const V2& a, const V2& b) { return (a.x - o.x) * (b.z - o.z) - (a.z - o.z) * (b.x - o.x); }

// Convex hull, counter-clockwise (Andrew's monotone chain).
std::vector<V2> Hull(std::vector<V2> p) {
    std::sort(p.begin(), p.end(), [](const V2& a, const V2& b) { return a.x < b.x || (a.x == b.x && a.z < b.z); });
    if (p.size() < 3) return p;
    std::vector<V2> h(2 * p.size());
    size_t          k = 0;
    for (size_t i = 0; i < p.size(); ++i) {
        while (k >= 2 && Cross(h[k - 2], h[k - 1], p[i]) <= 0.0f) --k;
        h[k++] = p[i];
    }
    for (size_t i = p.size() - 1, t = k + 1; i-- > 0;) {
        while (k >= t && Cross(h[k - 2], h[k - 1], p[i]) <= 0.0f) --k;
        h[k++] = p[i];
    }
    h.resize(k - 1);
    return h;
}

float SegmentDistance(const V2& a, const V2& b, const V2& q) {
    float dx = b.x - a.x, dz = b.z - a.z, l2 = dx * dx + dz * dz;
    float t  = l2 > 1e-9f ? std::clamp(((q.x - a.x) * dx + (q.z - a.z) * dz) / l2, 0.0f, 1.0f) : 0.0f;
    float ex = a.x + dx * t - q.x, ez = a.z + dz * t - q.z;
    return std::sqrt(ex * ex + ez * ez);
}

// > 0: distance outside the polygon; < 0: depth inside.
float SignedDistance(const std::vector<V2>& h, const V2& q) {
    if (h.empty()) return 1e3f;
    if (h.size() == 1) return SegmentDistance(h[0], h[0], q);
    float d      = 1e9f;
    bool  inside = h.size() >= 3;
    for (size_t i = 0; i < h.size(); ++i) {
        const V2& a = h[i];
        const V2& b = h[(i + 1) % h.size()];
        d           = std::min(d, SegmentDistance(a, b, q));
        if (Cross(a, b, q) < 0.0f) inside = false;
    }
    return inside ? -d : d;
}

glm::vec3 XZ(const glm::vec3& v) { return {v.x, 0.0f, v.z}; }

}  // namespace

const char* ToString(BodyMode m) {
    switch (m) {
        case BodyMode::Off: return "Off";
        case BodyMode::Balance: return "Balance";
        case BodyMode::Fall: return "Fall";
        case BodyMode::Airborne: return "Airborne";
        case BodyMode::Ground: return "Ground";
        case BodyMode::Limp: return "Limp";
    }
    return "?";
}

void ActiveBody::Init(const Skeleton* sk, const AnimSet* anims, Ragdoll* rd, PhysicsWorld* world, const std::string& idleSlot) {
    sk_       = sk;
    anims_    = anims;
    rd_       = rd;
    world_    = world;
    idleSlot_ = idleSlot;
    ref_.SetBind(*sk);
    if (const Clip* idle = anims_->Get(idleSlot_)) idle->Sample(0.0f, ref_, *sk);
    ComputeGlobals(*sk, ref_, refG_);
    tp_ = sp_ = ref_;
    tg_ = sg_ = refG_;
    // Measurements of the reference pose (character space).
    const auto& parts = rd_->Parts();
    const auto& m     = sk->Map();
    float       sole  = 1e9f;
    for (int i : {Ragdoll::FootL, Ragdoll::FootR}) {
        const RagdollPart& p = parts[static_cast<size_t>(i)];
        Xform              b = refG_[p.bone] * p.boneToBody;
        sole                                   = std::min(sole, b.pos.y - p.shape.half.y);
        footYaw_[i == Ragdoll::FootL ? 0 : 1] = YawOfQuat(b.rot);
    }
    refHips_ = refG_[m.hips].pos.y - sole;
    refCom_  = ComOverFeet(refG_);
    // The palms (laid flat on the ground in a fall, UpdateFall): in each hand bone's frame, the way
    // the fingers point and the way the palm faces, from the finger bones as they stand. (Thumb to
    // the inside, fingers forward, the palm faces down: fingers x (index - little finger) on the
    // left hand, the other way round on the right.)
    for (int sd = 0; sd < 2; ++sd) {
        const int h = m.hand[sd];
        if (h < 0) continue;
        const int       mid = m.finger[sd][2][0], idx = m.finger[sd][1][0], pk = m.finger[sd][4][0];
        const glm::vec3 hp  = refG_[h].pos;
        const glm::vec3 in  = sd == kLeft ? -kX : kX;
        glm::vec3 fingers   = SafeNormalize(mid >= 0 ? refG_[mid].pos - hp : hp - refG_[m.lowerArm[sd]].pos, -kUp);
        glm::vec3 palm      = idx >= 0 && pk >= 0 ? glm::cross(fingers, refG_[idx].pos - refG_[pk].pos) * (sd == kLeft ? 1.0f : -1.0f) : in;
        palm                = SafeNormalize(palm - fingers * glm::dot(palm, fingers), in);
        const glm::quat inv = glm::conjugate(refG_[h].rot);
        handFinger_[sd]     = inv * fingers;
        handPalm_[sd]       = inv * palm;
    }
    // Which bones start from the pose the body was let go in: up from the hips, all but the legs.
    boneKind_.assign(static_cast<size_t>(sk->Count()), 0);
    const int* clavicle = m.clavicle;
    for (int b = 0; b < sk->Count(); ++b) {
        unsigned char kind = 0;
        bool          aboveHips = false;
        for (int a = b; a >= 0; a = (*sk)[a].parent) {
            if (a == m.thigh[kLeft] || a == m.thigh[kRight]) {
                kind = 0;
                break;
            }
            if (a == m.upperArm[kLeft] || a == m.upperArm[kRight] || a == clavicle[kLeft] || a == clavicle[kRight]) kind = 2;  // the arm, from the collarbone down
            if (a == m.hips) {
                aboveHips = a != b;
                break;
            }
        }
        boneKind_[static_cast<size_t>(b)] = aboveHips ? (kind == 2 ? 2 : 1) : 0;
    }
}

glm::vec2 ActiveBody::ComOverFeet(const std::vector<Xform>& g) const {
    const auto& parts = rd_->Parts();
    glm::vec3   com(0.0f), feet(0.0f);
    for (int i = 0; i < Ragdoll::PartCount; ++i) {
        const RagdollPart& p = parts[static_cast<size_t>(i)];
        Xform              b = g[p.bone] * p.boneToBody;
        com += b.pos * p.mass;
        if (i == Ragdoll::FootL || i == Ragdoll::FootR) feet += b.pos * 0.5f;
    }
    com /= rd_->TotalMass();
    return glm::vec2(com.x - feet.x, com.z - feet.z);
}

void ActiveBody::Start(float facingYaw, bool alive, const Pose* fromPose) {
    facing_  = facingYaw;
    alive_   = alive;
    fromPoseOn_ = fromPose != nullptr && fromPose->local.size() == boneKind_.size();
    if (fromPoseOn_) fromPose_ = *fromPose;
    st_      = ActiveBodyState{};
    swing_   = Swing{};
    shift_   = Shift{};
    anchored_[0] = anchored_[1] = false;
    footFlat_[0] = footFlat_[1] = false;
    comRefSet_   = false;
    hipsYSet_    = false;
    wantOffSet_  = false;
    gcShare_[0] = gcShare_[1] = 0.0f;
    steadyTime_ = crouch_ = noFootTime_ = restTime_ = freeTime_ = 0.0f;
    armOn_ = armGate_ = 0.0f;
    landing_    = 0.0f;
    land_ = landUp_ = landGave_ = false;
    landV_ = landD_ = landTop_ = landHoldT_ = landW_ = landT_ = 0.0f;
    seated_     = 0.0f;
    sinceLand_  = 1e3f;
    lastTilt_   = -1.0f;
    tiltRate_   = 0.0f;
    awkward_    = 0.0f;
    postures_   = 0;
    lean_       = glm::vec3(0.0f);
    leanTime_   = 0.0f;
    react_      = 0.0f;
    reactDir_   = glm::vec3(0.0f);
    lookYaw_    = 0.0f;
    stepNeed_   = 0.0f;
    hurtSteps_  = 0;
    stagger_    = 0.0f;
    staggerStep0_ = 0;
    staggerCalm_  = 0.0f;
    staggerWheel_ = 0.0f;
    flinch_     = 0.0f;
    for (int sd = 0; sd < 2; ++sd) hitFlex_[sd] = 0.0f, hitFlexT_[sd] = 10.0f, hitFlexW_[sd] = 0.0f, hitFlexHigh_[sd] = false;
    flinchDir_  = glm::vec3(0.0f);
    give_ = giveVel_ = velSlow_ = glm::vec3(0.0f);
    {
        // Which arm leads: from where the body stands, so that it is not the same one every time.
        const glm::vec3 c = rd_->CentreOfMass();
        armBias_          = (static_cast<int>(std::floor(c.x * 37.0f) + std::floor(c.z * 53.0f)) & 1) ? 1 : -1;
    }
    knock_      = 0.0f;
    wound_      = -1;
    guardSide_  = -1;
    guardOn_    = 0.0f;
    deathTime_  = 0.0f;
    writhe_     = 0.0f;
    for (float& v : injury_) v = 0.0f;
    if (const Clip* idle = anims_->Get(idleSlot_)) refTime_ = 0.0f, idle->Sample(0.0f, ref_, *sk_);
    ComputeGlobals(*sk_, ref_, refG_);
    refCom_  = ComOverFeet(refG_);
    st_.mode = BodyMode::Balance;
    Sense(0.0f);
    if (!alive_) SetMode(BodyMode::Limp);
    else if (st_.hipsHeight > refHips_ + 0.5f) SetMode(BodyMode::Airborne);
    else SetMode(BodyMode::Balance);
}

void ActiveBody::Stop() {
    st_.mode = BodyMode::Off;
    support_ = 0.0f;
    if (rd_) rd_->Support(kQuatIdentity, kQuatIdentity, 0.0f, 0.0f, 0.0f, 0.0f);
}

void ActiveBody::SetMode(BodyMode m) {
    if (st_.mode == m && st_.modeTime > 0.0f) return;
    // (A change of behaviour moves the aims in one tick: a hand's went 100 degrees, and its muscle
    // chased that as a speed.)
    if (st_.mode != m && rd_) rd_->ForgetTargets();
    if (m != BodyMode::Balance) guardOn_ = 0.0f;  // back on its feet, the hand goes to the wound again
    st_.mode     = m;
    st_.modeTime = 0.0f;
    steadyTime_  = 0.0f;
    restTime_    = 0.0f;
    if (m != BodyMode::Balance) swing_.on = shift_.on = false;
    // (A landing lost is over: back on its feet later, the body does not pick it up again.)
    if (m != BodyMode::Balance) {
        land_ = landUp_ = false;
        landW_          = 0.0f;
    }
    if (m == BodyMode::Fall) {
        armStr_[0] = armStr_[1] = 1.0f;
        palmW_[0] = palmW_[1] = 0.0f;
        handDown_[0] = handDown_[1] = 0.0f;
        armHeld_[0] = armHeld_[1] = false;
        seated_             = 0.0f;
        st_.firstGroundPart = -1;
        st_.handsFirst      = false;
    }
}

void ActiveBody::OnHit(int part, const glm::vec3& point, const glm::vec3& impulse, float severity, bool wound, bool bullet) {
    if (!Active() || part < 0 || part >= Ragdoll::PartCount) return;
    knock_ = std::max(knock_, Saturate(severity));
    // Struck on the trunk or an arm (doc 06 2.1): the elbow on the side of the blow bends in front of
    // the body to cover it (both, for one in the middle); an arm that was struck, the other one comes
    // up. Not for a bullet: a shot curls the trunk, and a hand goes to the wound.
    const float j0 = glm::length(impulse);
    const bool  trunkOrArm = part == Ragdoll::Torso || part == Ragdoll::Spine || Ragdoll::IsArm(part);
    if (tuning.hitFlexOn && alive_ && !bullet && trunkOrArm && j0 > tuning.hitFlexFrom) {
        const auto&     m     = sk_->Map();
        const Xform     chest = rd_->BoneWorld(Ragdoll::Torso);
        const glm::quat R     = glm::normalize(chest.rot * glm::conjugate(refG_[m.chest].rot));
        const float     lat   = (glm::conjugate(R) * (point - chest.pos)).x;  // > 0: on the left
        const bool high  = Ragdoll::IsArm(part);
        const int  sides = high ? 1 << (1 - Ragdoll::SideOf(part)) : lat > 0.06f ? 1 << kLeft : lat < -0.06f ? 1 << kRight : 3;
        // (A blow that takes the feet is answered with the arms out for balance, not covered: with the
        // elbows in, the 95-135 N s staggers went down in half the steps and a 40 N s shove from in
        // front took 7 steps.)
        const float knock = Saturate((severity - tuning.hitFlexKnockFrom) / std::max(tuning.hitFlexKnockTo - tuning.hitFlexKnockFrom, 1e-3f));
        const float how   = Saturate((j0 - tuning.hitFlexFrom) / std::max(tuning.hitFlexFull - tuning.hitFlexFrom, 1e-3f)) * (1.0f - knock);
        for (int sd = 0; sd < 2; ++sd) {
            if (!((sides >> sd) & 1)) continue;
            // An arm already covering stays (no second wait), held on from this blow; a blow that takes
            // the feet still sends it out.
            const bool up    = hitFlexW_[sd] > 0.0f && hitFlexT_[sd] < tuning.hitFlexHold;
            hitFlex_[sd]     = std::max(how, up ? hitFlex_[sd] * (1.0f - knock) : 0.0f);
            hitFlexT_[sd]    = up ? tuning.hitFlexLatency : 0.0f;
            hitFlexHigh_[sd] = high;
        }
    }
    // A heavy shove or a blast: more than a push to be stepped out of, a stagger (tuning.stagger).
    if (tuning.stagger && alive_ && severity > tuning.staggerFrom) {
        if (stagger_ <= 0.0f) staggerStep0_ = st_.steps;
        stagger_     = std::max(stagger_, Saturate((severity - tuning.staggerFrom) / std::max(tuning.staggerFull - tuning.staggerFrom, 1e-3f)));
        staggerCalm_ = 0.0f;
    }
    // A shove only pushes: the push itself is what has to be stepped out of.
    if (!wound) return;
    float     j   = glm::length(impulse);
    glm::vec3 dir = j > 1e-4f ? impulse / j : glm::vec3(0.0f);
    // The muscles of the part give, and those of its neighbours a little.
    // (A leg that is shot stops carrying: it gives almost completely.)
    float hurt   = std::clamp(0.35f + j * 0.02f, Ragdoll::IsLeg(part) ? 0.8f : 0.35f, 0.9f);
    injury_[part] = std::max(injury_[part], hurt);
    const auto& parts = rd_->Parts();
    for (int i = 0; i < Ragdoll::PartCount; ++i) {
        if (parts[static_cast<size_t>(i)].parent == part || parts[static_cast<size_t>(part)].parent == i) injury_[i] = std::max(injury_[i], hurt * 0.5f);
    }
    wound_      = part;
    guardSide_  = -1;
    guardOn_    = 0.0f;
    woundLocal_ = rd_->PartPose(part).Inverse().Apply(point);
    woundTime_  = 0.0f;
    flinchDir_  = SafeNormalize(glm::conjugate(YawQuat(facing_)) * XZ(dir), glm::vec3(0.0f));
    flinch_     = std::clamp(0.5f + j * 0.02f, 0.5f, 1.0f);
    // A wounded body gives way along the hit for a moment (it leans and steps that way).
    lean_ += XZ(dir) * std::min(0.12f, j * 0.012f);
    float l = glm::length(lean_);
    if (l > 0.15f) lean_ *= 0.15f / l;
    leanTime_ = 0.0f;
}

float ActiveBody::MatchPose(const glm::quat& rot, const std::vector<Xform>& globals) {
    match_    = true;
    matchRot_ = rot;
    matchG_   = globals;
    const auto& m = sk_->Map();
    float       off = 0.0f;
    for (const auto& [part, bone] : {std::pair{static_cast<int>(Ragdoll::Pelvis), m.hips}, std::pair{static_cast<int>(Ragdoll::Torso), m.chest}}) {
        glm::quat want = rd_->BodyRotFromBone(part, rot * globals[static_cast<size_t>(bone)].rot);
        off            = std::max(off, glm::length(QuatToScaledAxis(want * glm::conjugate(rd_->PartPose(part).rot))));
    }
    matchOff_ = off;
    return off;
}

void ActiveBody::Kill() {
    if (!Active() || !alive_) return;
    alive_           = false;
    strengthAtDeath_ = st_.strength;
    deathTime_       = 0.0f;
    SetMode(BodyMode::Limp);
}

bool ActiveBody::WantsAnimation() const {
    // (Not while a leg is still giving way: the animation knows nothing of the wound.)
    float legHurt = 0.0f;
    for (int p : {Ragdoll::ThighL, Ragdoll::ThighR, Ragdoll::CalfL, Ragdoll::CalfR}) legHurt = std::max(legHurt, injury_[p]);
    return alive_ && st_.mode == BodyMode::Balance && st_.modeTime > 1.2f && steadyTime_ >= tuning.recoverTime && legHurt < 0.2f;
}

// Feet on the ground after a drop, coming down at `speed` m/s: take it on the legs (UpdateBalance).
void ActiveBody::StartLanding(float speed) {
    land_      = true;
    landUp_    = false;
    landGave_  = false;
    landV_     = std::max(speed, 0.0f);
    landD_     = 0.0f;
    landT_     = 0.0f;
    landTop_   = st_.hipsHeight;
    // Held at the bottom longer the harder it was (a 7 m/s landing the whole of landHold).
    landHoldT_ = tuning.landHold * Saturate(speed / 7.0f);
    landing_   = 0.6f;  // (the arms come down from where they were)
    crouch_    = 0.0f;
    hipsYSet_  = false;
}

// The heavy-landing clip, measured: the hips' height in every frame (60 a second) against where
// they stand at its end; the feet touch where the hips come down through that height for the last
// time before the lowest frame, and they are back up where they rise to it again.
void ActiveBody::ReadLandClip() {
    landClipRead_ = true;
    landClip_     = anims_ ? anims_->Get("land_heavy") : nullptr;
    if (!landClip_ || landClip_->duration < 0.5f) {
        landClip_ = nullptr;
        return;
    }
    const int hb = sk_->Map().hips;
    const int n  = static_cast<int>(landClip_->duration * 60.0f) + 1;
    landDrop_.assign(static_cast<size_t>(n), 0.0f);
    for (int f = 0; f < n; ++f) {
        landClip_->Sample(std::min(static_cast<float>(f) / 60.0f, landClip_->duration), landPose_, *sk_);
        ComputeGlobals(*sk_, landPose_, landG_);
        landDrop_[static_cast<size_t>(f)] = -landG_[static_cast<size_t>(hb)].pos.y;
        if (f == n - 1) landHipsEnd_ = landPose_.local[static_cast<size_t>(hb)].rot;
    }
    const float stand = -landDrop_.back();
    for (float& d : landDrop_) d += stand;  // m below standing (< 0: above, in the air)
    landBottomF_ = static_cast<int>(std::max_element(landDrop_.begin(), landDrop_.end()) - landDrop_.begin());
    landTouchF_  = landBottomF_;
    while (landTouchF_ > 0 && landDrop_[static_cast<size_t>(landTouchF_ - 1)] >= 0.0f) --landTouchF_;
    landUpF_ = landBottomF_;
    while (landUpF_ < n - 1 && landDrop_[static_cast<size_t>(landUpF_)] > 0.02f) ++landUpF_;
}

float ActiveBody::LandPhase(float drop, bool rising) const {
    if (!landClip_ || landDrop_.empty()) return 0.0f;
    drop = std::clamp(drop, 0.0f, landDrop_[static_cast<size_t>(landBottomF_)]);
    if (!rising) {
        for (int f = landTouchF_; f <= landBottomF_; ++f)
            if (landDrop_[static_cast<size_t>(f)] >= drop) return static_cast<float>(f) / 60.0f;
        return static_cast<float>(landBottomF_) / 60.0f;
    }
    for (int f = landBottomF_; f <= landUpF_; ++f)
        if (landDrop_[static_cast<size_t>(f)] <= drop) return static_cast<float>(f) / 60.0f;
    return static_cast<float>(landUpF_) / 60.0f;
}

bool ActiveBody::GroundBelow(const glm::vec3& p, float range, glm::vec3& hit, glm::vec3* normal, float movingFrom) const {
    // A thing in motion is not ground: something thrown at the body that drops past it under the
    // centre of mass would read as "the floor is 20 cm below the hips", and the body would give up
    // as if it had sunk to its knees. The ray goes on through such things (faster than movingFrom).
    glm::vec3 from = p + kUp * 0.4f;
    const glm::vec3 to = p - kUp * range;
    for (int i = 0; i < 4; ++i) {
        RayHit h;
        if (!world_->Raycast(from, to, h, kGroundMask)) return false;
        if (h.tag.kind == BodyKind::Prop && glm::length(world_->LinearVelocity(h.body)) > movingFrom) {
            from = h.point - kUp * 0.01f;
            continue;
        }
        hit = h.point;
        if (normal) *normal = h.normal;
        return true;
    }
    return false;
}

// --------------------------------------------------------------------------------------------
// Sensing
// --------------------------------------------------------------------------------------------
void ActiveBody::Sense(float dt) {
    const auto& parts = rd_->Parts();
    st_.com = rd_->CentreOfMass();
    // The body's velocity shivers from substep to substep (a foot settling, a hand swinging); the
    // capture point and everything aimed from it would shiver with it. Smoothed over a few ticks.
    const glm::vec3 v = rd_->ComVelocity();
    st_.comVel        = dt > 0.0f ? st_.comVel + (v - st_.comVel) * Damp(1.0f / tuning.comVelSmoothing, dt) : v;
    bool support[Ragdoll::PartCount] = {};
    for (bool& t : st_.touching) t = false;
    impact_ *= std::exp(-dt / 0.16f);
    for (const ContactEvent& c : world_->Contacts()) {
        int a = rd_->PartOfBody(c.bodyA), b = rd_->PartOfBody(c.bodyB);
        if ((a >= 0) == (b >= 0)) continue;  // our own parts, or nothing of ours
        int       p = a >= 0 ? a : b;
        glm::vec3 n = a >= 0 ? c.normal : -c.normal;  // from the world towards the part
        st_.touching[p] = true;
        if (n.y > 0.55f) support[p] = true;
        // (By how much the push changed the part's speed: a part lying there gets a few cm/s of it.)
        if (p != Ragdoll::FootL && p != Ragdoll::FootR) impact_ = std::max(impact_, Saturate((c.impulse / std::max(parts[static_cast<size_t>(p)].mass, 0.1f) - 0.6f) / 2.0f));
    }
    for (int s = 0; s < 2; ++s) {
        // A foot is down when the world pushes on it from below, or when its sole is within a
        // couple of centimetres of the ground under it (contacts flicker, and the first tick after
        // the animation hands over has none yet).
        int              f    = s == kLeft ? Ragdoll::FootL : Ragdoll::FootR;
        Xform            fp   = rd_->PartPose(f);
        const glm::vec3& half = parts[static_cast<size_t>(f)].shape.half;
        float            low  = 1e9f;
        for (float sx : {-1.0f, 1.0f}) {
            for (float sz : {-1.0f, 1.0f}) low = std::min(low, fp.Apply(glm::vec3(sx * half.x, -half.y, sz * half.z)).y);
        }
        glm::vec3 hit;
        st_.footGap[s] = GroundBelow(fp.pos, 0.6f, hit) ? low - hit.y : 1e3f;
        bool onGround  = st_.footGap[s] < 0.025f;
        bool flat      = (fp.rot * kUp).y > 0.7f;
        if (onGround) st_.touching[f] = true;
        // A leg that has just been shot is no support, whatever its foot touches: the body has to
        // get onto the other one (it staggers, hops the hurt foot along, or goes down).
        const float hurt = std::max(injury_[s == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR], injury_[s == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR]);
        st_.planted[s]   = (support[f] || onGround) && flat && !(swing_.on && swing_.side == s) && hurt < 0.45f;
        if (onGround) support[f] = true;
    }
    for (int p = 0; p < Ragdoll::PartCount; ++p) st_.supported[p] = support[p];
    // Ground and heights.
    const Xform hips = rd_->BoneWorld(Ragdoll::Pelvis);
    glm::vec3   g;
    float       groundY = hips.pos.y - refHips_;
    if (GroundBelow(st_.com, 30.0f, g)) groundY = g.y;
    st_.hipsHeight = hips.pos.y - groundY;
    st_.fallHeight = st_.com.y - groundY;
    glm::vec3 trunk = rd_->BoneWorld(Ragdoll::Torso).pos - hips.pos;
    st_.tilt        = Degrees(std::acos(std::clamp(SafeNormalize(trunk, kUp).y, -1.0f, 1.0f)));
    // Support polygon and capture point.
    std::vector<V2> pts;
    glm::vec3       centre(0.0f);
    int             n = 0;
    for (int s = 0; s < 2; ++s) {
        int   f  = s == kLeft ? Ragdoll::FootL : Ragdoll::FootR;
        Xform fp = rd_->PartPose(f);
        if (!st_.planted[s]) continue;
        const glm::vec3& h = parts[static_cast<size_t>(f)].shape.half;
        for (float sx : {-1.0f, 1.0f}) {
            for (float sz : {-1.0f, 1.0f}) {
                glm::vec3 c = fp.Apply(glm::vec3(sx * h.x, -h.y, sz * h.z));
                pts.push_back({c.x, c.z});
            }
        }
        centre += fp.pos;
        ++n;
    }
    if (n == 0) {
        for (int s = 0; s < 2; ++s) centre += rd_->PartPose(s == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos * 0.5f;
    } else {
        centre /= static_cast<float>(n);
    }
    st_.support = centre;
    float h     = std::max(st_.com.y - groundY, 0.3f);
    st_.capture = XZ(st_.com) + XZ(st_.comVel) * std::sqrt(h / 9.81f);
    const std::vector<V2> hull = n > 0 ? Hull(pts) : std::vector<V2>{};
    st_.captureOut = n > 0 ? SignedDistance(hull, {st_.capture.x, st_.capture.z}) : 1e3f;
    st_.comOut     = n > 0 ? SignedDistance(hull, {st_.com.x, st_.com.z}) : 1e3f;
    bool anyFoot   = st_.touching[Ragdoll::FootL] || st_.touching[Ragdoll::FootR];
    noFootTime_    = anyFoot ? 0.0f : noFootTime_ + dt;
    st_.airTime    = noFootTime_;
    float speed    = rd_->MaxSpeed();
    restTime_      = speed < 0.4f ? restTime_ + dt : 0.0f;
}

// --------------------------------------------------------------------------------------------
// Placement and pose editing
// --------------------------------------------------------------------------------------------
Xform ActiveBody::PlaceAt(const glm::vec3& hipsPos, const glm::quat& rootRot) const {
    const int hips = sk_->Map().hips;
    return {hipsPos - rootRot * refG_[hips].pos, rootRot};
}

Xform ActiveBody::PlaceOnActualHips() const {
    const int   hips = sk_->Map().hips;
    const Xform w    = rd_->BoneWorld(Ragdoll::Pelvis);
    glm::quat   rot  = glm::normalize(w.rot * glm::conjugate(refG_[hips].rot));
    return {w.pos - rot * refG_[hips].pos, rot};
}

void ActiveBody::FootBodyTarget(int side, const glm::vec3& centreXZ, Xform& body) const {
    const RagdollPart& f = rd_->Parts()[static_cast<size_t>(side == kLeft ? Ragdoll::FootL : Ragdoll::FootR)];
    glm::vec3          hit, normal(kUp);
    glm::vec3          at(centreXZ.x, st_.support.y + 0.3f, centreXZ.z);
    float              y = st_.support.y - f.shape.half.y;
    if (GroundBelow(at, 1.5f, hit, &normal)) y = hit.y;
    glm::quat yaw = YawQuat(facing_ + footYaw_[side]);
    glm::quat tilt = normal.y > 0.7f ? FromTo(kUp, normal) : kQuatIdentity;
    body          = {glm::vec3(centreXZ.x, y + f.shape.half.y, centreXZ.z), glm::normalize(tilt * yaw)};
}

glm::vec3 ActiveBody::ClearStep(int side, const glm::vec3& fromXZ, glm::vec3 toXZ, float& lift, bool& over) const {
    const ActiveBodyTuning& T     = tuning;
    const RagdollPart&      f     = rd_->Parts()[static_cast<size_t>(side == kLeft ? Ragdoll::FootL : Ragdoll::FootR)];
    const float             base  = st_.support.y - f.shape.half.y;              // the floor the stance stands on
    const float             r     = std::min(f.shape.half.x, f.shape.half.z);    // the sole's half width: the swept ball
    const float             reach = std::max(f.shape.half.x, f.shape.half.z);    // the toe, ahead of the foot's centre
    glm::vec3               from = XZ(fromXZ), to = XZ(toXZ);
    // The floor (or a stair) under xz, looked for from just above the highest step up.
    auto floorAt = [&](const glm::vec3& xz, float& y) {
        glm::vec3 hit;
        if (!GroundBelow(glm::vec3(xz.x, base + T.stepUpMax + 0.05f - 0.4f, xz.z), 2.5f, hit)) return false;
        y = hit.y;
        return true;
    };
    const glm::vec3 d   = to - from;
    const float     len = glm::length(d);
    if (len > 0.02f) {
        // Two balls swept along the step, toe first: one just over the floor (what the foot would
        // kick), one just over the highest step up (what it cannot get over). A face (not a floor
        // or a ramp) met by the high one ends the step short of it; one met only by the low one is
        // stepped over.
        const glm::vec3 dir = d / len;
        const float     ext = len + reach;
        float           end = ext;
        RayHit          hi, lo;
        const glm::vec3 b(from.x, base + T.stepUpMax + r + 0.02f, from.z);
        if (world_->SweepSphere(b, b + dir * ext, r, hi, kGroundMask) && hi.normal.y < 0.7f) {
            end = hi.fraction * ext;
            to  = from + dir * std::max(end - reach - 0.02f, 0.0f);
        }
        const glm::vec3 a(from.x, base + r + 0.02f, from.z);
        float           top = 0.0f;
        if (world_->SweepSphere(a, a + dir * ext, r, lo, kGroundMask) && lo.normal.y < 0.7f && lo.fraction * ext < end - 0.01f &&
            floorAt(XZ(lo.point) + dir * r, top) && top > base + 0.02f) {
            lift = std::max(lift, top - base + T.stepClearance);
            over = true;
        }
    }
    // Up onto a stair: the sole clears its edge on the way.
    float y = 0.0f;
    if (floorAt(to, y) && y > base + 0.02f) {
        lift = std::max(lift, y - base + T.stepClearance);
        over = true;
    }
    return glm::vec3(to.x, toXZ.y, to.z);
}

float ActiveBody::LegTo(Pose& pose, std::vector<Xform>& g, const Xform& place, int side, const Xform& footBodyWorld) const {
    const auto&        m = sk_->Map();
    const RagdollPart& f = rd_->Parts()[static_cast<size_t>(side == kLeft ? Ragdoll::FootL : Ragdoll::FootR)];
    Xform              bone = place.Inverse() * (footBodyWorld * f.boneToBody.Inverse());
    glm::vec3          pole = CurrentPole(refG_, m.thigh[side], m.calf[side], m.foot[side], kFwd);
    float stretch = SolveTwoBone(*sk_, pose, g, m.thigh[side], m.calf[side], m.foot[side], bone.pos, pole, 1.0f, &bone.rot, 0.999f).stretch;
    if (anims_->HingesClean()) {
        CleanHingePose(pose, *sk_, anims_->Hinges(), 1, side);
        UpdateSubtree(*sk_, pose, g, m.thigh[side]);
    }
    return stretch;
}

void ActiveBody::ArmTo(Pose& pose, std::vector<Xform>& g, const Xform& place, int side, const glm::vec3& handWorld, const glm::vec3& poleWorld) const {
    const auto& m      = sk_->Map();
    glm::vec3   target = place.Inverse().Apply(handWorld);
    glm::vec3   pole   = glm::conjugate(place.rot) * poleWorld;
    SolveTwoBone(*sk_, pose, g, m.upperArm[side], m.lowerArm[side], m.hand[side], target, pole, 1.0f, nullptr, 0.98f);
    // The solve bends the elbow in the plane of the pole; the body's elbow is a hinge on the upper
    // arm, so the upper arm is rolled to put its hinge in that plane (else the muscle drives the
    // forearm sideways into the joint's limit).
    if (anims_->HingesClean()) {
        CleanHingePose(pose, *sk_, anims_->Hinges(), 0, side);
        UpdateSubtree(*sk_, pose, g, m.upperArm[side]);
    }
}

void ActiveBody::Bend(Pose& pose, std::vector<Xform>& g, int bone, const glm::vec3& axisChar, float angle) const {
    if (bone < 0 || std::abs(angle) < 1e-5f) return;
    int       p   = (*sk_)[bone].parent;
    glm::quat rot = glm::normalize(glm::angleAxis(angle, glm::normalize(axisChar)) * g[bone].rot);
    pose.local[bone].rot = p < 0 ? rot : glm::normalize(glm::conjugate(g[p].rot) * rot);
    UpdateSubtree(*sk_, pose, g, bone);
}

void ActiveBody::PartTargets(const Xform& place, const std::vector<Xform>& g, std::initializer_list<int> parts) {
    const auto& rp = rd_->Parts();
    for (int p : parts) target_[p] = rd_->BodyRotFromBone(p, place.rot * g[rp[static_cast<size_t>(p)].bone].rot);
}

// --------------------------------------------------------------------------------------------
// Update
// --------------------------------------------------------------------------------------------
void ActiveBody::Update(float dt) {
    if (!Active() || dt <= 0.0f) return;
    dtLast_ = dt;
    st_.time += dt;
    st_.modeTime += dt;
    if (const Clip* idle = anims_->Get(idleSlot_)) {
        refTime_ = std::fmod(refTime_ + dt, std::max(idle->duration, 0.1f));
        idle->Sample(refTime_, ref_, *sk_);
        ComputeGlobals(*sk_, ref_, refG_);
        refCom_ = ComOverFeet(refG_);
    }
    // Hits wear off.
    // (A leg takes longer to carry again than an arm to move again.)
    for (int i = 0; i < Ragdoll::PartCount; ++i) injury_[i] = std::max(0.0f, injury_[i] - dt * (!alive_ ? 0.0f : Ragdoll::IsLeg(i) ? 0.3f : 0.8f));
    leanTime_ += dt;
    if (leanTime_ > 0.4f) lean_ *= std::exp(-dt / 0.25f);
    knock_ = std::max(0.0f, knock_ - dt * 0.6f);
    woundTime_ += dt;
    sinceLand_ += dt;
    st_.strength = alive_ ? Saturate(1.0f - knock_) : 0.0f;
    Sense(dt);
    for (int i = 0; i < Ragdoll::PartCount; ++i) {
        mode_[i]        = DriveLocal;
        muscle_[i]      = Muscle{};
    }
    tp_      = ref_;
    tg_      = refG_;
    // The trunk's and the arms' aims start from the pose the body was in when it was let go (aiming,
    // carrying, reaching) and come to the behaviour's over a moment. Aimed from the standing pose at
    // once, someone hit with a rifle up had the arms and the back yanked down to it within a tick.
    // What a behaviour adds (a flinch, arms out, a hand to the wound) is laid on this from the start.
    if (fromPoseOn_ && alive_) {
        const float wt = Smooth01(st_.time / std::max(tuning.fromPoseTrunk, 1e-3f)), wa = Smooth01(st_.time / std::max(tuning.fromPoseArms, 1e-3f));
        if (wt >= 1.0f && wa >= 1.0f) {
            fromPoseOn_ = false;
        } else {
            for (size_t b = 0; b < boneKind_.size(); ++b) {
                if (boneKind_[b] == 0) continue;
                tp_.local[b].rot = glm::normalize(glm::slerp(fromPose_.local[b].rot, ref_.local[b].rot, boneKind_[b] == 2 ? wa : wt));
            }
            ComputeGlobals(*sk_, tp_, tg_);
        }
    }
    // Landing a drop: the hips, trunk, head and arms in the shape of the heavy-landing clip at the
    // frame whose hips are as far down as the body's are (the legs are the balance's own): the
    // deeper the legs had to give, the further into the clip's crouch, and back out of it as they
    // push up. The animation answers what the fall did, rather than the fall playing an animation.
    if (st_.mode == BodyMode::Balance && landW_ > 0.0f && alive_) {
        if (!landClipRead_) ReadLandClip();
        if (landClip_) {
            const float drop = std::max(refHips_ - st_.hipsHeight, 0.0f);
            landClip_->Sample(LandPhase(drop, landUp_), landPose_, *sk_);
            const float     w  = Smooth01(landW_);
            const int       hb = sk_->Map().hips;
            const glm::quat dh = glm::normalize(landPose_.local[static_cast<size_t>(hb)].rot * glm::conjugate(landHipsEnd_));
            tp_.local[static_cast<size_t>(hb)].rot = glm::normalize(glm::slerp(tp_.local[static_cast<size_t>(hb)].rot, dh * tp_.local[static_cast<size_t>(hb)].rot, w));
            for (size_t b = 0; b < boneKind_.size(); ++b)
                if (boneKind_[b] != 0) tp_.local[b].rot = glm::normalize(glm::slerp(tp_.local[b].rot, landPose_.local[b].rot, w));
            ComputeGlobals(*sk_, tp_, tg_);
        }
    }
    support_ = 0.0f;
    st_.matching = match_ && st_.mode == BodyMode::Ground;
    // Gone over an edge while falling over or lying (shoved off a roof, rolled off a ledge): nothing
    // under the body any more and a long way to the ground. That is a long fall, not a fall over,
    // and it lands as one (the landing hurts by its speed). Left in Fall, a body shoved off the
    // 10 m tower reached the floor unhurt.
    if ((st_.mode == BodyMode::Fall || st_.mode == BodyMode::Ground) && alive_) {
        bool held = false;
        for (int p = 0; p < Ragdoll::PartCount; ++p) held = held || st_.supported[p] || st_.touching[p];
        freeTime_ = held ? 0.0f : freeTime_ + dt;
        if (freeTime_ > tuning.airborneGiveUp && st_.fallHeight > tuning.highFall + refHips_ && st_.comVel.y < -1.0f) SetMode(BodyMode::Airborne);
    } else {
        freeTime_ = 0.0f;
    }
    switch (st_.mode) {
        case BodyMode::Balance: UpdateBalance(dt); break;
        case BodyMode::Fall: UpdateFall(dt); break;
        case BodyMode::Airborne: UpdateAirborne(dt); break;
        case BodyMode::Ground: UpdateGround(dt); break;
        case BodyMode::Limp: UpdateLimp(dt); break;
        default: return;
    }
    // A hurt part's muscles give: weaker, and softer (the spring loses what the strength does), but
    // as damped as before. With the strength cut alone, a hurt muscle held at full stiffness up to a
    // low cap and then had nothing left for its damping either: a shot limb went slack and flailed.
    for (int i = 0; i < Ragdoll::PartCount; ++i) {
        const float give = 1.0f - (Ragdoll::IsLeg(i) ? 0.95f : 0.85f) * injury_[i];
        muscle_[i].maxTorque *= give * std::max(tuning.tone, 0.0f);
        if (give < 1.0f && muscle_[i].hertz > 0.0f) {
            const float soft = std::sqrt(std::max(give, 0.01f));
            muscle_[i].hertz *= soft;  // the stiffness as the strength
            muscle_[i].ratio /= soft;  // the damping as it was
        }
    }
    // A blow just taken on the way down or lying: the muscles give for a moment (impact_).
    if (st_.mode == BodyMode::Fall || st_.mode == BodyMode::Ground) {
        for (int i = 0; i < Ragdoll::PartCount; ++i) muscle_[i].maxTorque *= 1.0f - 0.85f * impact_, muscle_[i].hertz *= 1.0f - 0.5f * impact_;
    }
    rd_->Drive(target_, mode_, muscle_, dt);
    const ActiveBodyTuning& T = tuning;
    if (st_.mode == BodyMode::Balance) CompensateGravity(T.gravityComp * st_.strength);
    // Falling and in the air the arms and the head still hold their own weight (reaching for the
    // ground, wheeling, the chin kept in): only the muscles' error held them before, and the softer
    // a muscle the further its limb hung below its aim. Lying down they rest on the floor, except
    // an arm on its way to a wound.
    else if (alive_ && (st_.mode == BodyMode::Fall || st_.mode == BodyMode::Airborne)) CompensateLimbs(T.gravityComp * std::max(st_.strength, 0.5f), true);
    else if (alive_ && st_.mode == BodyMode::Ground && !st_.matching) CompensateLimbs(T.gravityComp, false);
    st_.assist                = support_;
    st_.react = react_, st_.crouch = crouch_, st_.flinch = flinch_, st_.give = give_, st_.shifting = shift_.on;
    for (int i = 0; i < Ragdoll::PartCount; ++i) st_.injury[i] = injury_[i];
    rd_->Support(target_[Ragdoll::Pelvis], target_[Ragdoll::Torso], T.supportPelvis * support_, T.supportChest * support_, T.supportHz, dt);
}

// --------------------------------------------------------------------------------------------
// Gravity compensation
// --------------------------------------------------------------------------------------------
void ActiveBody::CompensateGravity(float strength) {
    if (strength <= 0.0f) return;
    const auto&     parts = rd_->Parts();
    const int       n     = std::min(static_cast<int>(parts.size()), static_cast<int>(Ragdoll::PartCount));
    const glm::vec3 g     = kUp * 9.81f;
    float           m[Ragdoll::PartCount] = {};
    glm::vec3       c[Ragdoll::PartCount] = {};
    for (int i = 0; i < n; ++i) {
        m[i] = parts[static_cast<size_t>(i)].mass;
        c[i] = rd_->PartPose(i).pos;
    }
    static const int kLeg[2][3] = {{Ragdoll::ThighL, Ragdoll::CalfL, Ragdoll::FootL}, {Ragdoll::ThighR, Ragdoll::CalfR, Ragdoll::FootR}};
    // The legs on the ground, and the share of the weight each takes (by where the centre of mass
    // is between the feet).
    bool  stance[2] = {false, false};
    float share[2]  = {0.0f, 0.0f};
    bool  inStance[Ragdoll::PartCount] = {};
    for (int sd = 0; sd < 2; ++sd) {
        stance[sd] = st_.planted[sd] && !(swing_.on && swing_.side == sd);
        if (stance[sd])
            for (int p : kLeg[sd]) inStance[p] = true;
    }
    if (stance[kLeft] && stance[kRight]) {
        glm::vec3 fl = XZ(c[Ragdoll::FootL]), fr = XZ(c[Ragdoll::FootR]), d = fl - fr;
        share[kLeft]  = Saturate(glm::dot(XZ(st_.com) - fr, d) / std::max(glm::dot(d, d), 1e-4f));
        share[kRight] = 1.0f - share[kLeft];
    } else {
        for (int sd = 0; sd < 2; ++sd) share[sd] = stance[sd] ? 1.0f : 0.0f;
    }
    // A hurt leg does not hold its share of the weight: the body sinks on that side, and the
    // balance has to deal with it (shift to the other leg, step, or go down).
    for (int sd = 0; sd < 2; ++sd) share[sd] *= 1.0f - 0.9f * std::max(injury_[kLeg[sd][0]], injury_[kLeg[sd][1]]);
    // A leg takes up the load over a few hundredths of a second, as muscles do: handed the whole
    // weight in the tick its foot lands, the leg shoots straight and the body bounces off it.
    for (int sd = 0; sd < 2; ++sd) {
        if (!stance[sd]) gcShare_[sd] = 0.0f;
        else gcShare_[sd] += (1.0f - gcShare_[sd]) * Damp(1.0f / tuning.gravityCompRamp, dtLast_);
    }
    // What hangs from each joint, in the tree rooted at the pelvis, the stance legs left out.
    float     subM[Ragdoll::PartCount] = {};
    glm::vec3 subMC[Ragdoll::PartCount] = {};
    for (int i = 0; i < n; ++i) {
        if (inStance[i]) continue;
        for (int k = i; k >= 0; k = parts[static_cast<size_t>(k)].parent) {
            subM[k] += m[i];
            subMC[k] += m[i] * c[i];
        }
    }
    // +tau on the part, -tau on its parent; no more than the muscle can.
    auto add = [&](int part, glm::vec3 tau) {
        float cap = muscle_[part].maxTorque, l = glm::length(tau);
        if (l > cap) tau *= cap / std::max(l, 1e-6f);
        rd_->AddJointTorque(part, tau * strength);
    };
    // Joints holding up what hangs from them: the trunk, the head, the arms, a leg in the air.
    for (int k = 0; k < n; ++k) {
        if (parts[static_cast<size_t>(k)].parent < 0 || inStance[k]) continue;
        add(k, glm::cross(subMC[k] - subM[k] * rd_->JointPivot(k), g));
    }
    // The stance legs hold up everything above them (the upper body: all but the stance legs).
    // Each pushes on it at its hip with a force F; on two feet each pushes along its own line from
    // ankle to hip, so that the two lean on each other like the sides of a frame and the ankles
    // have nothing to twist. (Splitting the weight between the feet and letting each leg carry its
    // share like a cantilever is a static answer too, but one that squeezes the ground between the
    // feet: tens of N m on each ankle, the front foot's toes up and the back foot's heel up, far
    // past what a sole can hold, and the feet were kicked over.) The hips then hold what turns the
    // upper body, and each joint below passes on what the one above it holds.
    const float     Mu = subM[Ragdoll::Pelvis];
    const glm::vec3 cu = Mu > 0.0f ? subMC[Ragdoll::Pelvis] / Mu : c[Ragdoll::Pelvis];
    const glm::vec3 Wu = g * Mu;
    glm::vec3       F[2]{}, hipX[2]{}, kneeX[2]{}, ankleX[2]{};
    for (int sd = 0; sd < 2; ++sd) {
        if (!stance[sd]) continue;
        hipX[sd]   = rd_->JointPivot(kLeg[sd][0]);
        kneeX[sd]  = rd_->JointPivot(kLeg[sd][1]);
        ankleX[sd] = rd_->JointPivot(kLeg[sd][2]);
    }
    if (stance[kLeft] && stance[kRight]) {
        const glm::vec3 uL = SafeNormalize(hipX[kLeft] - ankleX[kLeft], kUp), uR = SafeNormalize(hipX[kRight] - ankleX[kRight], kUp);
        const float     k = glm::dot(uL, uR), det = 1.0f - k * k, bL = glm::dot(uL, Wu), bR = glm::dot(uR, Wu);
        float           aL = det > 0.02f ? (bL - k * bR) / det : -1.0f, aR = det > 0.02f ? (bR - k * bL) / det : -1.0f;
        if (aL >= 0.0f && aR >= 0.0f) {
            F[kLeft]  = uL * aL;
            F[kRight] = uR * aR;
        } else {  // legs side by side (or no frame to lean on): the weight shared out by where it is
            F[kLeft]  = Wu * share[kLeft];
            F[kRight] = Wu * share[kRight];
        }
    } else {
        for (int sd = 0; sd < 2; ++sd)
            if (stance[sd]) F[sd] = Wu;
    }
    for (int sd = 0; sd < 2; ++sd) F[sd] *= gcShare_[sd];
    // What the hips must add to hold the upper body from turning, shared by how loaded each leg is
    // (gcShare_ is 0 for a leg not on the ground).
    glm::vec3 hipsTurn(0.0f);
    for (int sd = 0; sd < 2; ++sd)
        if (stance[sd]) hipsTurn -= glm::cross(hipX[sd] - cu, F[sd]);
    const float loaded = std::max(gcShare_[kLeft] + gcShare_[kRight], 1e-3f);
    for (int sd = 0; sd < 2; ++sd) {
        if (!stance[sd]) continue;
        const int       th = kLeg[sd][0], ca = kLeg[sd][1], fo = kLeg[sd][2];
        const glm::vec3 tauHip = hipsTurn * (gcShare_[sd] / loaded);
        add(th, -tauHip);  // +tauHip on the pelvis
        const glm::vec3 Wth = g * m[th], Wca = g * m[ca];
        const glm::vec3 tauKnee = tauHip + glm::cross(hipX[sd] - kneeX[sd], F[sd]) + glm::cross(c[th] - kneeX[sd], Wth);
        add(ca, -tauKnee);  // +tauKnee on the thigh
        glm::vec3 tauAnkle = tauKnee + glm::cross(kneeX[sd] - ankleX[sd], F[sd] + Wth) + glm::cross(c[ca] - ankleX[sd], Wca);
        // The ankle's part lands on the foot, a part light enough that a large torque spins it
        // faster than the solver can stop within a step: no more than a sole can hold.
        const float soleShare = tuning.soleShare;
        if (soleShare > 0.0f) {
            // The ground holds the foot against the ankle's torque by where it presses on the sole:
            // the torque needs the centre of pressure at r from the ankle (r = -(up x tau_foot) / load).
            // Kept inside the sole (soleShare of the way from the ankle to each of its edges: none
            // at 0), the torque is what that place gives; none about the vertical (only friction
            // would hold that).
            const float     load = glm::dot(F[sd] + Wth + Wca, kUp);
            const Xform     fp   = rd_->PartPose(fo);
            const glm::vec3 half = parts[static_cast<size_t>(fo)].shape.half;
            if (load > 1.0f) {
                const glm::vec3 r  = glm::cross(kUp, tauAnkle) / load;
                const glm::vec3 ax = fp.rot * glm::vec3(1, 0, 0), az = fp.rot * glm::vec3(0, 0, 1);
                const glm::vec3 c  = fp.pos - ankleX[sd];  // the sole's middle from the ankle
                const float     cx = glm::dot(c, ax), cz = glm::dot(c, az);
                const float     x  = std::clamp(glm::dot(r, ax), soleShare * (cx - half.x), soleShare * (cx + half.x));
                const float     z  = std::clamp(glm::dot(r, az), soleShare * (cz - half.z), soleShare * (cz + half.z));
                glm::vec3       rh = ax * x + az * z;
                rh -= kUp * glm::dot(rh, kUp);
                tauAnkle = load * glm::cross(rh, kUp);
            } else {
                tauAnkle = glm::vec3(0.0f);
            }
        } else {
            float l = glm::length(tauAnkle);
            if (l > tuning.ankleComp) tauAnkle *= tuning.ankleComp / l;
        }
        add(fo, -tauAnkle);  // +tauAnkle on the calf
    }
}

void ActiveBody::CompensateLimbs(float strength, bool head) {
    if (strength <= 0.0f) return;
    const auto&     parts = rd_->Parts();
    const glm::vec3 g     = kUp * 9.81f;
    auto hold = [&](int part, std::initializer_list<int> below) {
        // Only a muscle that is aiming somewhere (not one that only resists, lying still).
        const Muscle& mu = muscle_[part];
        if (mu.hertz <= 0.0f || mu.still || mu.maxTorque <= 0.0f) return;
        float     m = 0.0f;
        glm::vec3 mc(0.0f);
        for (int k : below) {
            const float mk = parts[static_cast<size_t>(k)].mass;
            m += mk;
            mc += mk * rd_->PartPose(k).pos;
        }
        glm::vec3 tau = glm::cross(mc - m * rd_->JointPivot(part), g);
        const float l = glm::length(tau);
        if (l > mu.maxTorque) tau *= mu.maxTorque / l;
        rd_->AddJointTorque(part, tau * strength);
    };
    for (int sd = 0; sd < 2; ++sd) {
        const int ua = sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR, fa = sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR,
                  ha = sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR;
        // (An arm already on the ground is held up by it.)
        if (st_.touching[ha] || st_.touching[fa]) continue;
        hold(ua, {ua, fa, ha});
        hold(fa, {fa, ha});
        hold(ha, {ha});
    }
    if (head) hold(Ragdoll::Head, {Ragdoll::Head});
}

// --------------------------------------------------------------------------------------------
// Balance: ankle / hip strategy and stepping
// --------------------------------------------------------------------------------------------
void ActiveBody::UpdateBalance(float dt) {
    const ActiveBodyTuning& T = tuning;
    const auto&             m = sk_->Map();
    // A knock (a heavy hit) weakens the legs a little; it takes a stunning blow to drop the body at once.
    const float             s = alive_ ? 1.0f - 0.35f * Saturate(knock_) : 0.0f;
    int                     plantedCount = (st_.planted[0] ? 1 : 0) + (st_.planted[1] ? 1 : 0);
    // The flinch from a wound: there within 0.06 s, fading over the next second.
    const float fe = flinch_ > 0.0f && woundTime_ < 3.0f ? flinch_ * std::min(woundTime_ / 0.06f, 1.0f) * std::exp(-std::max(woundTime_ - 0.15f, 0.0f) / 0.5f) : 0.0f;
    // Outside postural torque: a small share, less still while the body reacts or flinches (it has to
    // be able to give).
    // (Only a third off for a flinch: with 80% off, a string of shots kept the trunk unheld for seconds
    // and pistol rounds in the chest put people on the floor.)
    support_ = s * glm::mix(T.supportShare, T.supportReact, Saturate(react_)) * (1.0f - 0.35f * fe);
    // Staggering, the legs tire with every step after the first few.
    const int   staggerSteps = st_.steps - staggerStep0_;
    const float tire = std::max(T.staggerLegs, 1.0f - T.staggerTire * static_cast<float>(std::max(staggerSteps - T.staggerFreeSteps, 0)));
    const float legs = 1.0f - stagger_ * (1.0f - tire);
    // (Staggering, the legs are not stunned by the blow, they are run: they carry the body at full
    // strength at first and tire step by step. Stunned as well, a 110 N s shove folded them in two
    // steps. From stunned to run over the first 0.3 of a stagger: switched at once, a shove just
    // past staggerFrom had legs a sixth stronger than one just short of it.)
    const float legS = alive_ ? glm::mix(s, legs, Saturate(stagger_ / 0.3f)) : 0.0f;
    // The lean into the run comes in over the first steps (doc 06 2.2: progressive).
    // (All at once, a 147 N s shove tipped the body over in 0.35 s before a foot had moved.)
    const float staggerIn = Saturate(static_cast<float>(staggerSteps) / static_cast<float>(T.staggerFreeSteps + 1));
    st_.stagger      = stagger_;
    st_.staggerSteps = stagger_ > 0.0f ? staggerSteps : 0;
    st_.legStrength  = legs;

    // Dropping onto the feet (handed over in the last few tens of centimetres of a drop, or shoved
    // off a ledge): nothing under the feet and coming down fast. That is a landing to be taken, by
    // the airborne behaviour that puts the legs under the body and lands on them. (Left balancing,
    // a body handed over 0.2 m above the floor at 6 m/s met it with its legs held straight, and they
    // folded in a tick.)
    if (T.landOn && !land_ && !st_.supported[Ragdoll::FootL] && !st_.supported[Ragdoll::FootR] && plantedCount == 0 && st_.comVel.y < -2.5f && alive_) {
        SetMode(BodyMode::Airborne);
        UpdateAirborne(dt);
        return;
    }
    // Landing a drop (StartLanding): the hips' aim goes down along a path that brakes the body at a
    // steady rate, as hard as the legs must to stop it within the squat (no harder than they can,
    // landBrake body weights; no softer than a person lands, 2.5). Held at the bottom a moment for a
    // hard landing, then up. Past what the legs push, the aim stops at the bottom of the squat with
    // the body still sinking: the leg muscles strain at their full strength there and give.
    if (land_) {
        landT_ += dt;
        const float floorD = std::max(landTop_ - refHips_ * T.landSquat, 0.0f);
        if (!landUp_) {
            const float most = (T.landBrake - 1.0f) * 9.81f, least = 1.5f * 9.81f;
            const float need = landD_ < floorD ? landV_ * landV_ / (2.0f * (floorD - landD_)) : most;
            landV_           = std::max(landV_ - std::clamp(need, least, most) * dt, 0.0f);
            landD_ += landV_ * dt;
            if (landD_ >= floorD) {
                landGave_ = landGave_ || landV_ > 0.3f;
                landD_    = floorD;
                landV_    = 0.0f;
            }
            if (landV_ <= 0.0f && (landHoldT_ -= dt) <= 0.0f) landUp_ = true;
        } else {
            landD_ = std::max(landD_ - T.landRise * dt, 0.0f);
        }
        // Once the body has stopped sinking, held and pushed back up from where the hips are, the
        // aim no more than landAhead over them: a person comes up out of a deep landing, the legs do
        // not spring it back. (Sunk 0.19 m past the bottom of the path, the legs at full strength
        // threw the body up at 1.3 m/s, the feet left the floor and one leg came down straight.)
        // (Not for ever: a body that cannot rise is let go of after landStuck seconds.)
        const float depth = landTop_ - st_.hipsHeight;
        if (landV_ <= 0.0f && st_.comVel.y > -0.3f && landT_ < T.landStuck) landD_ = std::max(landD_, std::min(depth - T.landAhead, floorD + 0.3f));
        if (landUp_ && landD_ <= 0.0f) land_ = false;
    }
    landW_         = land_ ? std::min(landW_ + dt / 0.06f, 1.0f) : std::max(landW_ - dt / 0.3f, 0.0f);
    st_.landing    = landW_;
    st_.landDepth  = land_ ? landD_ : 0.0f;
    st_.landGave   = landGave_;

    // Lost?
    // (Landing from a drop the legs give a long way before they push back: not yet a fall. Taking
    // a landing, down to the bottom of the squat, a little past it.)
    landing_         = std::max(landing_ - dt, 0.0f);
    const float low  = land_ ? std::min(T.fallHeight, T.landFloor) : landing_ > 0.0f ? std::min(T.fallHeight, 0.42f) : T.fallHeight;
    // (Down in a landing the trunk leans over the knees on purpose: the clip leans landTilt more.
    // By how far down the hips are, as the clip's lean is: by the planned depth, the allowance was
    // gone while the hips, rising behind the plan, were still 0.33 m down and the trunk leaning 39
    // deg, and a good landing walked off a 2.5 m wall was called a fall. Fading with the clip's
    // hold on the trunk once the landing is over.)
    const float tiltMax = T.fallTilt + T.landTilt * Smooth01(landW_) * Saturate((refHips_ - st_.hipsHeight) / 0.3f);
    // Where the lean is going (its rate smoothed over a few ticks: the trunk shivers as feet land).
    if (lastTilt_ >= 0.0f && dt > 0.0f) tiltRate_ += ((st_.tilt - lastTilt_) / dt - tiltRate_) * Damp(1.0f / 0.05f, dt);
    lastTilt_ = st_.tilt;
    // Taking a landing with the weight over the feet (the capture point inside them), the trunk may
    // fold down over the knees, the chest to the thighs, without the body falling: a person landing
    // off a run folds so. Lost only past landTiltMost. (At 2.8 m/s off a 2.5 m wall the body was
    // stopped, capture point inside the feet, hips 0.58 m up, when the trunk folding at 500 deg/s
    // was called tipping over.)
    // (Within a step of the feet, urgentOut, counts: walked off a 2.5 m wall at a jog, the capture
    // point 5 cm past the toes was called a fall at 0.17 s, the trunk folding at 400 deg/s, though
    // one step catches it.)
    const bool  landHeld  = land_ && st_.captureOut < T.urgentOut;
    const float tiltLimit = landHeld ? std::max(tiltMax, T.landTiltMost) : tiltMax;
    const bool tipping = !landHeld && st_.tilt > tiltMax * 0.6f && st_.tilt + std::max(tiltRate_, 0.0f) * T.lookAhead > tiltMax;
    // The chest bent back over the hips (the standing pose's own curve is zero; + is backwards).
    float arch = 0.0f;
    {
        const Xform     pel  = rd_->BoneWorld(Ragdoll::Pelvis), che = rd_->BoneWorld(Ragdoll::Torso);
        const glm::quat R    = glm::normalize(pel.rot * glm::conjugate(refG_[m.hips].rot));
        const glm::vec3 want = SafeNormalize(R * (refG_[m.chest].pos - refG_[m.hips].pos), kUp), is = SafeNormalize(che.pos - pel.pos, kUp);
        arch                 = -Degrees(std::asin(std::clamp(glm::dot(glm::cross(want, is), R * kX), -1.0f, 1.0f)));
    }
    // Bent over something: the trunk or the head borne up by what the body fell against (a table,
    // a car's bonnet, a crate). The legs no longer hold it; it slides off or folds over.
    // (Well bent over: an upright trunk brushing something is leaning on it, not lying over it.)
    const bool draped = (st_.supported[Ragdoll::Torso] || st_.supported[Ragdoll::Spine] || st_.supported[Ragdoll::Head]) && st_.tilt > 25.0f;
    const char* why = st_.tilt > tiltLimit                        ? "tilt"
                      : tipping                                   ? "tipping over"
                      : arch > T.archMax                          ? "back arched"
                      : draped                                    ? "bent over something"
                      : st_.hipsHeight < refHips_ * low           ? "hips low"
                      : noFootTime_ > T.airborneGiveUp            ? "no foot down"
                      : st_.steps > T.maxSteps                    ? "too many steps"
                      : knock_ > 0.85f                            ? "knocked out"
                      : swing_.on && swing_.t > swing_.time + 0.3f ? "step found no ground"
                                                                  : nullptr;
    if (why) {
        st_.lostReason = why;
        if (noFootTime_ > T.airborneGiveUp && st_.fallHeight > T.highFall + refHips_) SetMode(BodyMode::Airborne);
        else SetMode(BodyMode::Fall);
        UpdateFall(dt);
        return;
    }

    const glm::quat face = YawQuat(facing_);
    const glm::vec3 left = face * kX;
    // --- Stepping ---------------------------------------------------------------------------
    auto footPose = [&](int side) { return rd_->PartPose(side == kLeft ? Ragdoll::FootL : Ragdoll::FootR); };
    auto planTarget = [&](int side, float timeLeft) {
        int       stance = 1 - side;
        glm::vec3 sc     = XZ(footPose(stance).pos);
        // Where the capture point will be when the foot lands: on one foot it runs away from the
        // stance foot as e^(w t) (the body is an inverted pendulum over it), so a step aimed at
        // where it is now lands short and the next step has further to go.
        float     w      = std::sqrt(9.81f / std::max(st_.com.y - st_.support.y, 0.5f));
        glm::vec3 cp     = st_.planted[stance] ? sc + (st_.capture - sc) * std::exp(w * std::max(timeLeft, 0.0f)) : st_.capture;
        glm::vec3 dir    = SafeNormalize(cp - (st_.planted[stance] ? sc : XZ(st_.support)), face * kFwd);
        // (Staggering, short of it: the body is still going when the foot lands.)
        glm::vec3 t      = cp + dir * (T.stepOvershoot - T.staggerShort * stagger_);
        // Keep the feet apart sideways (no crossing) and the step within reach.
        float lat  = glm::dot(t - sc, left) * (side == kLeft ? 1.0f : -1.0f);
        if (lat < T.stanceWidth) t += left * ((T.stanceWidth - lat) * (side == kLeft ? 1.0f : -1.0f));
        glm::vec3 d = t - sc;
        float     l = glm::length(d);
        if (l > T.stepMax) t = sc + d * (T.stepMax / l);
        return t;
    };
    auto beginSwing = [&](int side, const glm::vec3& to, bool fixed, bool held) {
        swing_.on   = true;
        swing_.test = fixed;
        swing_.held = held;
        swing_.side = side;
        swing_.t    = 0.0f;
        swing_.from = footPose(side);
        FootBodyTarget(side, to, swing_.to);
        {
            float len   = glm::length(XZ(swing_.to.pos - swing_.from.pos));
            swing_.time = std::clamp(T.stepTime + T.stepTimePerM * (len - 0.25f), T.stepTime * 0.9f, T.stepTimeMax);
            swing_.time = std::max(swing_.time, len / T.swingSpeed);
            swing_.lift = std::clamp(T.stepLift + T.stepLiftPerM * len, T.stepLiftMin, T.stepLiftMax);
        }
        swing_.over    = false;
        swing_.posture = false;
        const glm::vec3 clear = ClearStep(side, swing_.from.pos, to, swing_.lift, swing_.over);
        if (glm::length(XZ(clear - to)) > 1e-3f) FootBodyTarget(side, clear, swing_.to);
        lastSwing_    = side;
        st_.swingSide = side;
        ++st_.steps;
    };
    // Where a foot goes to stand as the standing animation has it, beside the other one.
    auto standBeside = [&](int side) {
        glm::vec3 d = refG_[m.foot[side]].pos - refG_[m.foot[1 - side]].pos;
        d.y         = 0.0f;
        return XZ(footPose(1 - side).pos) + face * d;
    };
    if (testStepSide_ >= 0 && !swing_.on) {
        shift_        = Shift{true, true, testStepSide_, 0.0f, testStepOffset_};
        testStepSide_ = -1;
    }
    // Calm on an awkward stance (the feet too wide, too close, one far ahead of the other, as the
    // steps that caught a push left them)?
    {
        const bool calm = plantedCount == 2 && !swing_.on && !shift_.on && st_.captureOut < 0.0f && glm::length(XZ(st_.comVel)) < T.settleSpeed * 0.5f &&
                          sinceLand_ > T.stepAlternate && postures_ < T.posturesMax;
        awkward_ = calm && glm::length(XZ(footPose(kLeft).pos) - standBeside(kLeft)) > T.postureOff ? awkward_ + dt : 0.0f;
    }
    // Down in a landing the heels come up off the ground (a foot on its toes is not counted as
    // planted): that is no call for a step, nor for squaring up. Only the capture point leaving the
    // feet is (landing on the run). (Stepping out of the bottom of a 3 m landing, the hips at 0.4 m,
    // tipped the body over.)
    const bool deepLand = land_ && st_.hipsHeight < refHips_ * 0.75f;
    // (The need for a step that went away before the reaction time was up is forgotten.)
    if (swing_.on || plantedCount == 0 || !(st_.captureOut > T.supportMargin || (plantedCount == 1 && !deepLand))) stepNeed_ = 0.0f;
    if (shift_.on && !swing_.on) {
        // Moving the weight over the stance foot (the two-foot balance below aims there); the foot
        // lifts once the centre of mass is over it. Moving fast or a foot off: the reactive
        // stepping takes over.
        shift_.t += dt;
        const glm::vec3 sc   = XZ(footPose(1 - shift_.side).pos);
        const float     off  = std::abs(glm::dot(XZ(st_.com) - sc, left));
        const bool      fast = !shift_.test && glm::length(XZ(st_.comVel)) > T.settleSpeed * 1.5f;
        const bool      away = !shift_.test && st_.captureOut > std::max(shift_.startOut, T.supportMargin) + T.shiftAbort;
        if (!st_.planted[1 - shift_.side] || fast || away) {
            shift_.on = false;
        } else if (off < T.shiftDone || shift_.t > T.shiftTime || !st_.planted[shift_.side]) {
            // (The foot that is to step may come off by itself as the weight leaves it: it steps.)
            shift_.on = false;
            beginSwing(shift_.side, shift_.test ? XZ(footPose(shift_.side).pos) + face * shift_.offset : standBeside(shift_.side), true, true);
            swing_.posture = shift_.posture;
        }
    } else if (swing_.on) {
        swing_.t += dt;
        float u = swing_.t / swing_.time;
        if (u < 0.6f && !swing_.test)  // keep aiming at the moving capture point (where the foot can go)
            FootBodyTarget(swing_.side, ClearStep(swing_.side, swing_.from.pos, planTarget(swing_.side, swing_.time - swing_.t), swing_.lift, swing_.over), swing_.to);
        int  f       = swing_.side == kLeft ? Ragdoll::FootL : Ragdoll::FootR;
        // Down only where it was meant to go (or once the step's time is up): a foot that brushes
        // the ground short of the target would plant behind the capture point, and the body, still
        // falling past it, needs another step at once.
        bool there   = glm::length(XZ(footPose(swing_.side).pos - swing_.to.pos)) < T.landReach || u >= 1.0f;
        bool landed  = u > 0.5f && there && st_.touching[f] && st_.footGap[swing_.side] < 0.025f;
        if (landed) {
            swing_.on     = false;
            st_.swingSide = -1;
            sinceLand_    = 0.0f;
        }
    } else if (plantedCount == 2 && st_.captureOut > T.supportMargin && glm::length(XZ(st_.comVel)) < T.settleSpeed &&
               sinceLand_ > T.stepAlternate && !deepLand) {
        // Slow, and the capture point just outside the feet (a stance left awkward by earlier
        // steps): stand on the foot nearer to where it is heading and bring the other one beside
        // it. (Where it is now can be nearer the foot the body is drifting away from: the weight
        // would be moved against the drift, and the drift grows meanwhile.)
        glm::vec3 to = st_.capture + XZ(st_.comVel) * T.shiftTime;
        float     dl = glm::length(XZ(footPose(kLeft).pos) - to), dr = glm::length(XZ(footPose(kRight).pos) - to);
        shift_       = Shift{true, false, dl < dr ? kRight : kLeft, 0.0f, glm::vec3(0.0f), st_.captureOut};
    } else if (awkward_ > T.postureWait && !deepLand) {
        // Squared up as a person does once the stumble is over: the weight onto the foot that
        // carries more of it, the other brought back beside it.
        awkward_ = 0.0f;
        ++postures_;
        const float dl = glm::length(XZ(footPose(kLeft).pos - st_.com)), dr = glm::length(XZ(footPose(kRight).pos - st_.com));
        shift_         = Shift{true, false, dl > dr ? kLeft : kRight, 0.0f, glm::vec3(0.0f), st_.captureOut, true};
    } else if (plantedCount > 0 && (st_.captureOut > T.supportMargin || (plantedCount == 1 && !deepLand)) &&
               (stepNeed_ += dt) < (st_.captureOut > T.urgentOut || sinceLand_ < 0.6f ? T.urgentTime : T.reactTime)) {
        // A step is needed, and the reaction time is not up yet: the push is fought in place (a
        // foot knocked off the ground reaches back for it). Within a run of steps the next one
        // follows sooner: the legs are already stepping.
    } else if (plantedCount > 0 && (st_.captureOut > T.supportMargin || (plantedCount == 1 && !deepLand))) {
        stepNeed_ = 0.0f;
        // Staggering on legs as tired as they get, and still running out of its feet: this step is
        // not taken, the body goes down.
        if (stagger_ > 0.0f && tire <= T.staggerLegs + 1e-4f) {
            st_.lostReason = "stumbled off its feet";
            SetMode(BodyMode::Fall);
            UpdateFall(dt);
            return;
        }
        // The capture point left the feet, or a foot is off the ground and not stepping (knocked
        // up, or a landing that bounced): step, the free foot first.
        // Which foot: the one on the side the body is falling to, otherwise the one behind.
        glm::vec3 dir = SafeNormalize(st_.capture - XZ(st_.support), face * kFwd);
        int       side;
        if (plantedCount == 1) {
            side = st_.planted[kLeft] ? kRight : kLeft;
            // The free leg is free because it has been shot: it gets one try at catching the body
            // (a stagger onto it). When that is not enough the leg has given way, and the body
            // goes down the way a person does, arms first.
            if (std::max(injury_[side == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR], injury_[side == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR]) >= 0.45f &&
                ++hurtSteps_ > 1) {
                st_.lostReason = "leg gave way";
                SetMode(BodyMode::Fall);
                UpdateFall(dt);
                return;
            }
        } else {
            float lat = glm::dot(dir, left);
            if (std::abs(lat) > 0.6f) side = lat > 0.0f ? kLeft : kRight;
            else {
                float bl = glm::dot(XZ(footPose(kLeft).pos) - XZ(st_.support), dir);
                float br = glm::dot(XZ(footPose(kRight).pos) - XZ(st_.support), dir);
                side     = std::abs(bl - br) < 0.03f ? 1 - lastSwing_ : (bl < br ? kLeft : kRight);
            }
            // Within a run of steps the feet take turns: lifting the foot that just came down
            // would leave the body on the other one, the far one, falling away from it. Sideways
            // that is a shuffle: out with the leading foot, the other closes in, out again.
            if (sinceLand_ < T.stepAlternate) side = 1 - lastSwing_;
        }
        beginSwing(side, planTarget(side, T.stepTime), false, false);
    } else if (plantedCount == 0 && !swing_.on) {
        stepNeed_ = 0.0f;
        // Neither foot is down (lifted by the hit): put the one nearer the capture point under it.
        float dl  = glm::length(XZ(footPose(kLeft).pos) - st_.capture), dr = glm::length(XZ(footPose(kRight).pos) - st_.capture);
        int   side = dl < dr ? kLeft : kRight;
        swing_.on   = true;
        swing_.test = false;
        swing_.held = false;
        swing_.side = side;
        swing_.t    = 0.0f;
        swing_.from = footPose(side);
        swing_.time = T.stepTime;
        swing_.lift = T.stepLiftMin;
        swing_.over = false;
        FootBodyTarget(side, ClearStep(side, swing_.from.pos, st_.capture, swing_.lift, swing_.over), swing_.to);
        st_.swingSide = side;
    }

    st_.postureStep = (swing_.on && swing_.posture) || (shift_.on && shift_.posture);
    // A stagger is over once the body stands on both feet with the capture point inside them.
    if (stagger_ > 0.0f) {
        staggerCalm_ = plantedCount == 2 && !swing_.on && st_.captureOut < 0.0f ? staggerCalm_ + dt : 0.0f;
        if (staggerCalm_ > 0.4f) stagger_ = std::max(0.0f, stagger_ - dt * 2.0f);
    }

    // --- Where the pelvis should be -----------------------------------------------------------
    const Xform hips = rd_->BoneWorld(Ragdoll::Pelvis);
    {
        // Knees: bent by how hard the body is reacting (and by a flinch), let up slowly.
        const float ct = T.reactCrouch * Saturate(react_) + 0.05f * fe;
        if (crouch_ < ct) crouch_ = std::min(ct, crouch_ + 0.6f * dt);
        else crouch_ = std::max(ct, crouch_ - dt * 0.25f);
    }
    // The stance feet's targets: where they were put down, laid flat on the ground (re-taken when
    // the foot has slipped well away from it, or was not down).
    Xform stanceFoot[2];
    for (int sd = 0; sd < 2; ++sd) {
        Xform fp = footPose(sd);
        if (!st_.planted[sd]) {
            // Off the ground and not stepping: reach for the ground under it, flat. Aiming the leg
            // at the foot where it is would let a foot that bounced up pull its own target up
            // after it (the knee bends, the foot rises further, the hips drop).
            anchored_[sd] = false;
            const RagdollPart& f = rd_->Parts()[static_cast<size_t>(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR)];
            glm::vec3          hit, normal(kUp);
            stanceFoot[sd] = fp;
            if (!(swing_.on && swing_.side == sd) && GroundBelow(fp.pos, 0.6f, hit, &normal) && normal.y > 0.7f) {
                stanceFoot[sd] = {glm::vec3(fp.pos.x, hit.y + f.shape.half.y, fp.pos.z),
                                  glm::normalize(FromTo(kUp, normal) * YawQuat(YawOfQuat(fp.rot)))};
            }
            continue;
        }
        bool slipped = anchored_[sd] && (glm::length(XZ(fp.pos - anchor_[sd].pos)) > 0.05f ||
                                         std::abs(AngleDiff(YawOfQuat(fp.rot), YawOfQuat(anchor_[sd].rot))) > 0.25f);
        if (!anchored_[sd] || slipped) {
            const RagdollPart& f = rd_->Parts()[static_cast<size_t>(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR)];
            glm::vec3          hit, normal(kUp);
            glm::quat          flat = YawQuat(YawOfQuat(fp.rot));
            float              y    = fp.pos.y;
            if (GroundBelow(fp.pos, 0.6f, hit, &normal) && normal.y > 0.7f) {
                flat = glm::normalize(FromTo(kUp, normal) * flat);
                y    = hit.y + f.shape.half.y;
            }
            anchor_[sd]   = {glm::vec3(fp.pos.x, y, fp.pos.z), flat};
            anchored_[sd] = true;
        }
        stanceFoot[sd] = anchor_[sd];
    }
    // Ground under the planted feet: where they were put down (a foot rocking on its edge does not
    // move the ground), else under the hips.
    float ground = hips.pos.y - st_.hipsHeight;
    {
        float sum = 0.0f;
        int   n   = 0;
        for (int sd = 0; sd < 2; ++sd) {
            if (!st_.planted[sd]) continue;
            const RagdollPart& f = rd_->Parts()[static_cast<size_t>(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR)];
            sum += anchor_[sd].pos.y - f.shape.half.y;
            ++n;
        }
        if (n > 0) ground = sum / static_cast<float>(n);
    }
    glm::vec3 want;
    if (swing_.on || plantedCount < 2) {
        // One foot down: let the body travel towards the step, keep it up.
        want       = XZ(hips.pos) + XZ(st_.comVel) * dt;
        comRefSet_ = false;
        // A deliberate step keeps the weight over the stance foot while the other one is up.
        if (swing_.on && swing_.held && st_.planted[1 - swing_.side]) {
            glm::vec3 sc = XZ(footPose(1 - swing_.side).pos);
            glm::vec3 d  = (sc - XZ(st_.com)) * T.holdGain - XZ(st_.comVel) * T.comDamping;
            float     l  = glm::length(d);
            want += l > 0.1f ? d * (0.1f / l) : d;
        }
    } else {
        // Both feet down: hold the centre of mass on a point inside the feet. The pelvis is aimed
        // so that the capture point (where the body would come to rest) goes back to that point.
        glm::vec3 com = XZ(st_.com);
        glm::vec3 mid = XZ(st_.support);
        if (!comRefSet_) {
            comRef_    = com;
            comRefSet_ = true;
        }
        // It drifts to where the standing animation carries the centre of mass over its feet (a
        // staggered stance has it over the back foot, not halfway between the feet): pulling it
        // anywhere else asks the ankles for more than a sole can push, and a foot tips up.
        if (shift_.on) {
            // Before a deliberate step: over the foot that will stay (a little inside it).
            glm::vec3 sc = XZ(footPose(1 - shift_.side).pos), so = XZ(footPose(shift_.side).pos);
            comRef_ += (sc + SafeNormalize(so - sc, left) * 0.02f - comRef_) * Damp(T.shiftRate, dt);
        } else {
            comRef_ += (mid + face * glm::vec3(refCom_.x, 0.0f, refCom_.y) - comRef_) * Damp(0.8f, dt);
        }
        // Keep the held point well inside the feet.
        if (!shift_.on) {
            glm::vec3 d = comRef_ - mid;
            float     l = glm::length(d);
            float     r = std::max(0.02f, glm::length(XZ(footPose(kLeft).pos - footPose(kRight).pos)) * 0.25f);
            if (l > r) comRef_ = mid + d * (r / l);
        }
        float     hgt     = std::max(st_.com.y - ground, 0.5f);
        glm::vec3 capture = com + XZ(st_.comVel) * std::sqrt(hgt / 9.81f);
        glm::vec3 aim     = comRef_ + lean_;
        // Staggering, the balance does not stop the run: it aims ahead of the body along it, so the
        // next step is needed as soon as this one lands. (Without it the legs, strong at first,
        // caught a 147 N s shove in eight steps.)
        if (stagger_ > 0.0f && glm::length(XZ(st_.comVel)) > 0.2f) aim += SafeNormalize(XZ(st_.comVel), kFwd) * (T.staggerAhead * stagger_ * staggerIn);
        want = XZ(hips.pos) + (aim - capture) * T.comGain - XZ(st_.comVel) * T.comDamping;
        glm::vec3 d = want - XZ(hips.pos);
        float     l = glm::length(d);
        // (Taking a landing the knees fold in a tenth of a second and carry the hips back with
        // them: the aim may run further ahead to keep the weight over the feet.)
        const float aimMax = land_ ? T.landAimMax : 0.15f;
        if (l > aimMax) want = XZ(hips.pos) + d * (aimMax / l);
        // Standing steady: settle the facing to the feet, if both are flat and point about the way
        // the body faces (a twisted or tipped foot says nothing about where the person faces).
        float yl = YawOfQuat(footPose(kLeft).rot) - footYaw_[kLeft], yr = YawOfQuat(footPose(kRight).rot) - footYaw_[kRight];
        float dl = AngleDiff(yl, facing_), dr = AngleDiff(yr, facing_);
        bool  flat = (footPose(kLeft).rot * kUp).y > 0.95f && (footPose(kRight).rot * kUp).y > 0.95f;
        if (flat && std::abs(dl) < 0.5f && std::abs(dr) < 0.5f) facing_ = WrapAngle(facing_ + 0.5f * (dl + dr) * Damp(1.0f, dt));
    }
    // The aim moves across the ground at a limited rate: when a step lands, the two-foot balance
    // takes over from "follow the body" and would otherwise throw the aim 15 cm in one tick (the
    // stance legs kick the body to get there).
    {
        glm::vec3 off = XZ(want - hips.pos);
        if (!wantOffSet_) {
            wantOff_    = off;
            wantOffSet_ = true;
        }
        glm::vec3 d   = off - wantOff_;
        float     l   = glm::length(d), mx = (land_ ? T.landShift : T.hipsShift) * dt;
        wantOff_ += l > mx ? d * (mx / l) : d;
        want = XZ(hips.pos) + wantOff_;
    }
    want.y = ground + refHips_ - crouch_;
    // Taking a landing: down the braking path from where the hips touched.
    if (land_) want.y = std::min(want.y, ground + landTop_ - landD_);
    // No higher than the legs on the ground can reach with the knees still a little bent (feet wide
    // apart or one ahead of the other put the hips lower than in the standing animation).
    {
        const auto& sm = sk_->Map();
        float       lower = 0.0f;  // the most any leg needs (not the sum: each leg asks it of the same hips)
        for (int sd = 0; sd < 2; ++sd) {
            // Feet on the ground, and the stepping foot where it will land (the hips must let it
            // reach the ground there). A foot just in the air would drag the hips down after it.
            bool swingLeg = swing_.on && swing_.side == sd;
            if (!swingLeg && !st_.planted[sd]) continue;
            // The leg about to step does not hold the hips down while the weight moves off it: it
            // would bend the other knee deep just as that leg takes the whole body (the trailing
            // foot of a staggered stance is far behind the hips once they are over the front one).
            if (shift_.on && !swing_.on && shift_.side == sd) continue;
            const RagdollPart& f = rd_->Parts()[static_cast<size_t>(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR)];
            // The stepping leg reaches from where the hips will be when it lands (over the middle
            // of the step), not from where they are as it lifts: measured from here, a long step
            // pulls the hips down far more than the landing needs. The other foot counts even if
            // it rocked off the ground this tick (its target is then the ground under it).
            glm::vec3 at = want;
            if (swingLeg) {
                glm::vec3 mid = 0.5f * (stanceFoot[1 - sd].pos + swing_.to.pos);
                at.x = mid.x, at.z = mid.z;
            }
            const Xform place = PlaceAt(at, YawQuat(facing_));
            glm::vec3          thigh = place.Apply(refG_[sm.thigh[sd]].pos);
            glm::vec3          ankle = ((swingLeg ? swing_.to : stanceFoot[sd]) * f.boneToBody.Inverse()).pos;
            float len = glm::length(refG_[sm.calf[sd]].pos - refG_[sm.thigh[sd]].pos) + glm::length(refG_[sm.foot[sd]].pos - refG_[sm.calf[sd]].pos);
            float reach = len * T.legReach;
            float hz    = glm::length(XZ(thigh - ankle));
            if (hz >= reach) continue;  // out of reach sideways: stepping deals with that
            float maxY = ankle.y + std::sqrt(reach * reach - hz * hz);
            float need = thigh.y - maxY;
            // The stepping foot needs the reach only as it comes down: the hips go down over the
            // swing, not at lift-off (a stance knee asked to bend at once bends faster than the
            // body can sink and lifts its own foot off the ground).
            if (swingLeg) need *= Saturate(swing_.t / (swing_.time * 0.7f));
            lower = std::max(lower, need);
        }
        want.y -= lower;
        // The height the hips are held at: lower at once when the legs cannot reach, higher only
        // slowly (half as fast on one foot). A target well above the hips makes the stance leg
        // push hard, and one leg pushing hard while the other steps launches the body (a hop).
        if (!hipsYSet_) {
            hipsY_    = std::min(want.y, hips.pos.y);
            hipsYSet_ = true;
        }
        // Lower: fast, but not in one tick (a target that drops several centimetres at once bends
        // the stance knee faster than the body can follow it down, and the light foot lifts off
        // instead).
        // (Not while taking a landing: the path is the rate, metres a second down at first.)
        if (land_) hipsY_ = want.y;
        else if (want.y < hipsY_) hipsY_ = std::max(want.y, hipsY_ - T.hipsDrop * dt);
        else if (plantedCount > 0) hipsY_ = std::min(want.y, hipsY_ + T.hipsRise * (plantedCount == 2 && !swing_.on ? 1.0f : 0.5f) * dt);
        want.y = hipsY_;
        // Nor further across from a planted foot than its leg reaches at that height: aimed beyond
        // reach, the stance leg straightens into a piston and kicks the body off the ground (after
        // a long step back, aiming the pelvis on over the front foot did just that).
        for (int pass = 0; pass < 2; ++pass) {
            for (int sd = 0; sd < 2; ++sd) {
                if ((swing_.on && swing_.side == sd) || !st_.planted[sd]) continue;
                if (shift_.on && !swing_.on && shift_.side == sd) continue;  // the leg about to step (see above)
                const RagdollPart& f     = rd_->Parts()[static_cast<size_t>(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR)];
                const Xform        place = PlaceAt(want, YawQuat(facing_));
                glm::vec3          thigh = place.Apply(refG_[sm.thigh[sd]].pos);
                glm::vec3          ankle = (stanceFoot[sd] * f.boneToBody.Inverse()).pos;
                float len = glm::length(refG_[sm.calf[sd]].pos - refG_[sm.thigh[sd]].pos) + glm::length(refG_[sm.foot[sd]].pos - refG_[sm.calf[sd]].pos);
                float     reach = len * T.legReach, dy = thigh.y - ankle.y;
                float     hzMax = std::sqrt(std::max(reach * reach - dy * dy, 0.0f));
                glm::vec3 d     = XZ(thigh - ankle);
                float     hz    = glm::length(d);
                if (hz <= hzMax || hz < 1e-4f) continue;
                glm::vec3 back = d * ((hz - hzMax) / hz);
                want.x -= back.x;
                want.z -= back.z;
            }
        }
        wantOff_ = XZ(want - hips.pos);
    }
    st_.hipsWant        = want;
    const Xform placeD  = PlaceAt(want, YawQuat(facing_));
    const Xform placeA  = PlaceOnActualHips();

    // --- Targets ------------------------------------------------------------------------------
    for (int sd = 0; sd < 2; ++sd) {
        if (swing_.on && swing_.side == sd) continue;
        st_.legStretch[sd] = LegTo(tp_, tg_, placeD, sd, stanceFoot[sd]);
    }
    // --- The rest of the body ---------------------------------------------------------------
    // How hard, and which way (character space, +x left, +z forward): from the capture point
    // against the feet. Quick to rise, slow to settle, so the arms do not snap back between steps.
    {
        float     a   = Saturate((st_.captureOut + T.reactAt) / std::max(T.reactAt + T.reactFull, 1e-3f));
        if (swing_.on) a = std::max(a, 0.45f);
        a             = std::max(a, 0.8f * Saturate(knock_));
        // Which way: where the body is going (its velocity). The capture point against the middle
        // of the feet says the same while both are down, but that middle jumps to the other foot the
        // moment one lifts, and then points the wrong way.
        glm::vec3 vel = glm::conjugate(face) * XZ(st_.comVel);
        glm::vec3 out = glm::conjugate(face) * XZ(st_.capture - st_.support);
        float     spd = glm::length(vel);
        a             = std::max(a, Saturate((spd - 0.20f) / 0.45f));
        glm::vec3 dir = spd > 0.12f ? vel / spd : (plantedCount == 2 ? SafeNormalize(out, glm::vec3(0.0f)) : glm::vec3(0.0f));
        react_       += (a - react_) * Damp(a > react_ ? 14.0f : 2.2f, dt);
        reactDir_    += (dir * a - reactDir_) * Damp(a > glm::length(reactDir_) ? 12.0f : 2.5f, dt);
        // The trunk's give: a spring pulled by the change in the body's velocity.
        velSlow_       += (vel - velSlow_) * Damp(1.0f / std::max(T.trunkGiveLag, 0.02f), dt);
        glm::vec3 pull  = (vel - velSlow_) * T.trunkGive;
        float     pl    = glm::length(pull);
        if (pl > T.trunkGiveMax) pull *= T.trunkGiveMax / pl;
        // Staggering, the trunk is carried ahead of the hips along the run, and held there.
        if (stagger_ > 0.0f && spd > 0.2f) pull += vel / spd * (T.staggerLean * stagger_ * staggerIn);
        const float w = kTwoPi * T.trunkGiveRate;
        giveVel_     += ((pull - give_) * (w * w) - giveVel_ * (2.0f * T.trunkGiveZeta * w)) * dt;
        give_        += giveVel_ * dt;
    }
    if (glm::length(give_) > 1e-3f) {
        const float     ang  = glm::length(give_);
        const glm::vec3 axis = glm::cross(kUp, give_ / ang);
        // Mostly at the waist: the whole trunk leans, as it does about a person's hips.
        Bend(tp_, tg_, rd_->Parts()[Ragdoll::Spine].bone, axis, ang * 0.7f);
        Bend(tp_, tg_, m.chest, axis, ang * 0.3f);
        // The head stays level (the neck takes the lean back), as the inner ear keeps a person's.
        if (m.head >= 0) Bend(tp_, tg_, m.head, axis, -ang * T.headLevel);
    }
    // The arms answer after a reaction time (0.1 s of nerves, then they ease in): aimed the instant
    // the body is struck they read as a machine (46 deg within 0.08 s, measured).
    // (They come in over armEase and go out over half a second: never in one tick.)
    armOn_   = react_ > 0.08f ? armOn_ + dt : 0.0f;
    armGate_ = armOn_ > T.armLatency ? std::min(1.0f, armGate_ + dt / T.armEase) : react_ > 0.08f ? armGate_ : std::max(0.0f, armGate_ - dt / 0.5f);
    const float armGate = Smooth01(armGate_);
    // (The wheel turns once a second. At 1.5, as the arms in a long fall turn, the shoulder could
    // not keep up: 44 deg behind its aim with the muscle past its strength.)
    if (stagger_ > 0.0f) staggerWheel_ = std::fmod(staggerWheel_ + dt * kTwoPi, kTwoPi);
    if (react_ > 0.01f) {
        const glm::vec3 d = reactDir_;  // already scaled by the reaction
        // Trunk: leans against the fall, most of it in the chest.
        if (glm::length(d) > 1e-3f && T.trunkReact > 0.0f) {
            glm::vec3 axis = glm::cross(kUp, -SafeNormalize(d, kFwd));
            float     ang  = T.trunkReact * glm::length(d);
            Bend(tp_, tg_, rd_->Parts()[Ragdoll::Spine].bone, axis, ang * 0.4f);
            Bend(tp_, tg_, m.chest, axis, ang * 0.6f);
        }
        // Head: turns and dips towards where the body is going (where the next step lands).
        // It turns at a head's pace: the direction of a stumble changes faster than anyone looks round.
        if (T.headLook > 0.0f && m.head >= 0) {
            float want = glm::length(d) > 0.05f ? std::clamp(std::atan2(d.x, std::max(d.z, 0.25f * glm::length(d))), -1.0f, 1.0f) * T.headLook * glm::length(d) : 0.0f;
            lookYaw_  += std::clamp(want - lookYaw_, -T.headLookRate * dt, T.headLookRate * dt);
            Bend(tp_, tg_, m.head, kUp, lookYaw_);
            Bend(tp_, tg_, m.head, tg_[m.head].rot * glm::conjugate(refG_[m.head].rot) * kX, 0.15f * std::max(d.z, 0.0f));
        }
        // Arms: out from the shoulders, shifted against the fall. Falling sideways, the far arm goes
        // up (the counterweight) and the near one out and down (towards the ground it may meet).
        for (int sd = 0; sd < 2; ++sd) {
            const float     side = sd == kLeft ? 1.0f : -1.0f;
            const glm::vec3 sh   = tg_[m.upperArm[sd]].pos;
            const float     arm  = glm::length(refG_[m.lowerArm[sd]].pos - refG_[m.upperArm[sd]].pos) + glm::length(refG_[m.hand[sd]].pos - refG_[m.lowerArm[sd]].pos);
            const float     away = -d.x * side;  // > 0: this arm is on the side away from the fall
            // (One arm leads and reaches a little forward, the other trails: two arms never do the same.)
            const float lead = (sd == kLeft ? 1.0f : -1.0f) * static_cast<float>(armBias_);
            glm::vec3 hand = sh + glm::vec3(side * 0.80f, -0.30f + 0.75f * away + 0.06f * lead, 0.05f + 0.12f * lead) * arm;
            hand          -= glm::vec3(d.x, 0.0f, d.z) * T.armShift;
            // Falling back the arms come forward and up; falling forward they trail behind.
            hand.y        += std::max(-d.z, 0.0f) * 0.30f * arm;
            glm::vec3 rel  = hand - sh;
            float     len  = glm::length(rel);
            if (len > arm * 0.84f) rel *= arm * 0.84f / len;  // elbows bent, not locked
            // (A shot is not a shove: the arms do not fly out for it.)
            const float     shot = wound_ >= 0 && woundTime_ < 1.5f ? 0.3f : 1.0f;
            const float     w    = std::sqrt(Saturate(react_ * T.armReact * (lead > 0.0f ? 1.0f : 0.8f) * shot)) * armGate;
            glm::vec3 goal = glm::mix(tg_[m.hand[sd]].pos, sh + rel, w);
            // Staggering (doc 06 2.2): going forward or to a side, both hands come out ahead the way
            // it is going, low, to catch the ground (ArmsBrace); going back, they wheel in circles
            // that go back over the top, both together, turning the body forward against the fall
            // (ArmsWindmill: a limb swung the way the body tips takes the tip out of the body).
            const float sw = Saturate(stagger_ / 0.3f) * armGate;
            if (sw > 0.0f) {
                const glm::vec3 f    = SafeNormalize(d, kFwd);
                const float     back = Saturate((-f.z - 0.3f) / 0.4f);
                glm::vec3       brace = glm::vec3(side * 0.15f + f.x * 0.55f, -0.35f, std::max(f.z, 0.0f) * 0.55f + 0.25f) * arm;
                const float     a     = staggerWheel_ + (sd == kLeft ? 0.0f : 0.5f);
                glm::vec3       wheel = glm::vec3(side * 0.30f, 0.05f + 0.45f * std::sin(a), 0.20f + 0.45f * std::cos(a)) * arm;
                glm::vec3       want  = glm::mix(brace, wheel, back);
                const float     wl    = glm::length(want);
                if (wl > arm * 0.84f) want *= arm * 0.84f / wl;
                goal = glm::mix(goal, sh + want, sw);
            }
            // The solved arm fades in from the standing one: the solve bends the elbow its own way
            // even with the hand where it was, and switched on whole it snapped the elbow round.
            const float blend = Saturate(std::max(w, sw) * 5.0f);
            if (blend > 0.0f) {
                const int bones[3] = {m.upperArm[sd], m.lowerArm[sd], m.hand[sd]};
                glm::quat before[3];
                for (int k = 0; k < 3; ++k) before[k] = tp_.local[static_cast<size_t>(bones[k])].rot;
                ArmTo(tp_, tg_, placeD, sd, placeD.Apply(goal), placeD.rot * glm::vec3(side * 0.3f, -0.6f, -0.75f));
                if (blend < 1.0f) {
                    for (int k = 0; k < 3; ++k) {
                        glm::quat& r = tp_.local[static_cast<size_t>(bones[k])].rot;
                        r            = glm::normalize(glm::slerp(before[k], r, blend));
                    }
                    UpdateSubtree(*sk_, tp_, tg_, m.upperArm[sd]);
                }
            }
        }
    }
    // Struck on the trunk or an arm (OnHit): the elbow comes in front of the body, bent to
    // hitFlexAngle, the wrist across the chest (up to the face for the other arm struck), then out
    // as the arms answer the push. Each arm eases in over hitFlexIn s and down over hitFlexOut s,
    // on its own clock: a second blow on the other side does not snap an arm out. (In over 0.08 s
    // the arm turned some 1.5 rad at once: the hand jumped 23 rad/s in a tick and the shoulder ran
    // at 13 rad/s, past a person's ~12. Over 0.25 s the shoulder peaks near 9. Down over 0.25 s the
    // elbow opened 70 deg in 0.15 s and overshot by 15.)
    for (int sd = 0; sd < 2; ++sd) {
        hitFlexT_[sd]   += dt;
        const bool  on   = alive_ && hitFlexT_[sd] >= T.hitFlexLatency && hitFlexT_[sd] < T.hitFlexHold;
        const float goal = on ? hitFlex_[sd] : 0.0f;
        hitFlexW_[sd]   += std::clamp(goal - hitFlexW_[sd], -dt / std::max(T.hitFlexOut, 1e-3f), dt / std::max(T.hitFlexIn, 1e-3f));
        st_.hitFlex[sd]  = hitFlexW_[sd];
        if (hitFlexW_[sd] <= 0.0f) continue;
        const float     side = sd == kLeft ? 1.0f : -1.0f;
        const glm::vec3 sh   = tg_[m.upperArm[sd]].pos;
        const float     a    = glm::length(refG_[m.lowerArm[sd]].pos - refG_[m.upperArm[sd]].pos);
        const float     b    = glm::length(refG_[m.hand[sd]].pos - refG_[m.lowerArm[sd]].pos);
        // The wrist as far from the shoulder as an elbow bent hitFlexAngle puts it.
        const float     reach = std::sqrt(std::max(a * a + b * b + 2.0f * a * b * std::cos(T.hitFlexAngle), 1e-4f));
        const glm::vec3 dir   = glm::normalize(hitFlexHigh_[sd] ? glm::vec3(-side * 0.30f, 0.55f, 1.0f) : glm::vec3(-side * 0.35f, 0.10f, 1.0f));
        const int       bones[3] = {m.upperArm[sd], m.lowerArm[sd], m.hand[sd]};
        glm::quat       before[3];
        for (int k = 0; k < 3; ++k) before[k] = tp_.local[static_cast<size_t>(bones[k])].rot;
        ArmTo(tp_, tg_, placeD, sd, placeD.Apply(sh + dir * reach), placeD.rot * glm::vec3(side * 0.5f, -0.8f, 0.2f));
        const float w = Smooth01(hitFlexW_[sd]);
        for (int k = 0; k < 3; ++k) {
            glm::quat& r = tp_.local[static_cast<size_t>(bones[k])].rot;
            r            = glm::normalize(glm::slerp(before[k], r, w));
        }
        UpdateSubtree(*sk_, tp_, tg_, m.upperArm[sd]);
    }
    // Shot: the trunk curls about the wound, gives along the bullet, the shoulder that was hit goes
    // back, the head ducks.
    if (fe > 0.001f) {
        const glm::vec3 w    = glm::conjugate(placeD.rot) * (rd_->PartPose(wound_).Apply(woundLocal_) - placeD.pos);  // the wound, character space
        const float     side = w.x > 0.02f ? 1.0f : w.x < -0.02f ? -1.0f : 0.0f;
        Bend(tp_, tg_, rd_->Parts()[Ragdoll::Spine].bone, kX, T.flinchCurl * 0.4f * fe);
        Bend(tp_, tg_, m.chest, kX, T.flinchCurl * 0.6f * fe);
        if (glm::length(flinchDir_) > 0.5f) Bend(tp_, tg_, m.chest, glm::cross(kUp, flinchDir_), T.flinchGive * fe);
        Bend(tp_, tg_, m.chest, kUp, T.flinchTwist * fe * side * -flinchDir_.z);
        if (m.head >= 0) Bend(tp_, tg_, m.head, kX, T.flinchDuck * fe);
    }
    PartTargets(placeD, tg_, {Ragdoll::Pelvis, Ragdoll::Spine, Ragdoll::Torso, Ragdoll::Head, Ragdoll::UpperArmL, Ragdoll::UpperArmR, Ragdoll::ForeArmL,
                              Ragdoll::ForeArmR, Ragdoll::HandL, Ragdoll::HandR, Ragdoll::ThighL, Ragdoll::ThighR, Ragdoll::CalfL, Ragdoll::CalfR,
                              Ragdoll::FootL, Ragdoll::FootR});
    // A hand goes to the wound and stays on it: the one on that side (the other one for a wounded
    // arm). It is aimed from the chest as it is, at the wound where it is.
    int   guardSide = -1;
    float guard     = 0.0f;
    st_.guard       = 0.0f;
    if (alive_ && wound_ >= 0 && woundTime_ > T.guardDelay && woundTime_ < T.guardTime && wound_ != Ragdoll::Head) {
        const glm::vec3 at    = rd_->PartPose(wound_).Apply(woundLocal_);
        const Xform     chest = rd_->BoneWorld(Ragdoll::Torso);
        const glm::quat R     = glm::normalize(chest.rot * glm::conjugate(refG_[m.chest].rot));
        const Xform     placeC{chest.pos - R * refG_[m.chest].pos, R};
        const float     lat   = (glm::conjugate(R) * (at - chest.pos)).x;
        if (guardSide_ < 0)
            guardSide_ = Ragdoll::IsArm(wound_) ? 1 - Ragdoll::SideOf(wound_) : Ragdoll::SideOf(wound_) >= 0 ? Ragdoll::SideOf(wound_) : (lat >= 0.0f ? kLeft : kRight);
        guardSide = guardSide_;
        // (On its way over a quarter of a second, also when the wound is older than that: just
        // landed with it, the hand was there in one tick.)
        guardOn_ = std::min(1.0f, guardOn_ + dt / 0.25f);
        float in = std::min(Saturate((woundTime_ - T.guardDelay) / 0.25f), guardOn_), out = Saturate((T.guardTime - woundTime_) / 1.0f);
        guard    = in * in * (3.0f - 2.0f * in) * out;
        st_.guard = guard;
        Pose               gp = tp_;
        std::vector<Xform> gg = tg_;
        // The wrist stops a palm short of the wound.
        const glm::vec3 shoulder = rd_->BoneWorld(guardSide == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR).pos;
        const glm::vec3 wrist    = at - SafeNormalize(at - shoulder, kFwd) * 0.07f;
        ArmTo(gp, gg, placeC, guardSide, wrist, R * glm::vec3(guardSide == kLeft ? 0.7f : -0.7f, -0.6f, -0.2f));
        const int ua = guardSide == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR, fa = guardSide == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR,
                  ha = guardSide == kLeft ? Ragdoll::HandL : Ragdoll::HandR;
        const int bones[3] = {m.upperArm[guardSide], m.lowerArm[guardSide], m.hand[guardSide]};
        const int parts[3] = {ua, fa, ha};
        for (int i = 0; i < 3; ++i) {
            glm::quat want = rd_->BodyRotFromBone(parts[i], placeC.rot * gg[bones[i]].rot);
            target_[parts[i]] = glm::normalize(glm::slerp(target_[parts[i]], want, guard));
        }
        mode_[ua] = DriveKeepChild;
    }
    if (swing_.on) {
        float u = std::min(swing_.t / swing_.time, 1.0f);
        float e = u * u * (3.0f - 2.0f * u);
        st_.swingTarget = swing_.to.pos;
        st_.swingPhase  = swing_.t / swing_.time;
        // The foot comes down by how far it still has to go, not only by the clock: a foot that lags
        // its path (a long or late-aimed step) stays up until it is nearly over the target.
        // (Over something: up early and down late, so the sole is high wherever the thing is along the way.)
        float lift = swing_.over ? std::min(1.0f, 1.6f * std::sin(kPi * u)) : std::sin(kPi * u);
        if (u > 0.5f && u < 1.0f) {
            float rem = glm::length(XZ(footPose(swing_.side).pos - swing_.to.pos));
            lift      = std::max(lift, Saturate((rem - T.landReach * 0.5f) / T.landReach));
        }
        Xform at{glm::mix(swing_.from.pos, swing_.to.pos, e) + kUp * (swing_.lift * lift), NLerp(swing_.from.rot, swing_.to.rot, e)};
        if (swing_.t > swing_.time) {
            // Time up and still in the air: reach down for the ground, and in towards the hip. A
            // foot aimed wider or farther than the leg reaches from where the hips are (the weight
            // moved over the other foot first) comes down short of it, as a person's does.
            // (In within 0.25 s: the step gives up 0.3 s past its time.)
            const float     late = swing_.t - swing_.time;
            const glm::vec3 hip  = rd_->BoneWorld(swing_.side == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR).pos;
            const float     in   = Saturate(late / 0.25f);
            at.pos.y -= late * 0.4f;
            at.pos.x += (hip.x - at.pos.x) * in;
            at.pos.z += (hip.z - at.pos.z) * in;
        }
        sp_ = ref_;
        sg_ = refG_;
        LegTo(sp_, sg_, placeA, swing_.side, at);
        int sd = swing_.side;
        PartTargets(placeA, sg_, {sd == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR, sd == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR,
                                  sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR});
        mode_[sd == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR] = DriveKeepChild;
    }
    (void)m;
    // The legs on the ground hold the pelvis upright in the world (the hip pushes off the thigh as
    // it is); knees and ankles place it. The trunk and the head keep their place in the world.
    for (int sd = 0; sd < 2; ++sd) {
        if (swing_.on && swing_.side == sd) continue;
        if (T.stanceHoldsPelvis) mode_[sd == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR] = DriveKeepParent;
        // A planted ankle aims the shin in the world, pushing off the foot as it lies: the leg is
        // held from the ground up, and a foot that turned a little on the ground does not turn
        // the leg with it (nor the leg the foot).
        if (st_.planted[sd] && T.ankleHoldsShin) mode_[sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR] = DriveKeepParent;
    }
    mode_[Ragdoll::Spine] = DriveKeepChild;
    mode_[Ragdoll::Head]  = DriveKeepChild;
    // A planted foot that starts to tip (heel or toes off the ground: the ankle pushed the shin
    // harder than the sole can hold) is laid flat again by its ankle before it rolls off the
    // ground; the knee and the hip hold the leg meanwhile.
    for (int sd = 0; sd < 2; ++sd) {
        if ((swing_.on && swing_.side == sd) || !st_.planted[sd]) {
            footFlat_[sd] = false;
            continue;
        }
        const Xform     fp   = footPose(sd);
        const glm::vec3 up   = fp.rot * kUp, flat = anchor_[sd].rot * kUp;
        const float     tip  = Degrees(std::acos(std::clamp(glm::dot(up, flat), -1.0f, 1.0f)));
        if (tip > T.footTip) footFlat_[sd] = true;
        else if (tip < T.footTip * 0.4f) footFlat_[sd] = false;
        if (!footFlat_[sd]) continue;
        const int fo = sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR;
        mode_[fo]    = DriveKeepChild;
        target_[fo]  = glm::normalize(FromTo(up, flat) * fp.rot);
    }

    // --- Muscles ------------------------------------------------------------------------------
    for (int sd = 0; sd < 2; ++sd) {
        bool  swingLeg = swing_.on && swing_.side == sd;
        float hz       = swingLeg ? T.swingHz : T.stanceHz;
        int   th = sd == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR, ca = sd == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR,
            fo = sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR;
        // A lone stance leg moves the whole body, not just itself: damped for that load (with the
        // damping of a free limb the body bounces on it, and a bounce lifts the feet off). Not with
        // both feet down: the legs then close a loop through the ground, and two heavily damped
        // legs act as stiff velocity servos that fight each other (the feet creep, the hips sink).
        bool  alone = !swingLeg && (swing_.on || plantedCount < 2);
        float ratio = alone ? T.stanceDamping : swingLeg ? 1.0f : T.doubleDamping;
        // Braking a landing the legs work hard and fast (their strength is what caps the braking),
        // and hold more than they push while they give (landEccentric).
        if (land_ && !swingLeg) hz = std::max(hz, T.landHz);
        // (Damped through: a person's legs soak a landing up, they do not spring it back. At 9 Hz
        // and the two-foot ratio of 0.37 the hips came back up 0.2 m past their aim and the feet
        // left the ground, twice.)
        if (land_ && !swingLeg) ratio = std::max(ratio, T.landDamping);
        const float give = land_ && !landUp_ && !swingLeg ? T.landEccentric : 1.0f;
        muscle_[th] = {hz, ratio, T.hip * legS * give * (swingLeg ? 0.7f : 1.0f)};
        muscle_[ca] = {hz, ratio, T.knee * legS * give * (swingLeg ? 0.6f : 1.0f)};
        muscle_[fo] = {hz, ratio, T.ankle * legS * give * (swingLeg ? 0.3f : 1.0f)};
        // A planted foot stays flat while the leg leans over it: the ankle hardly resists a roll
        // (as the subtalar joint does), so a sideways load tilts the leg, not the foot onto its edge.
        // Nor does it turn the foot on the spot against the shin (a real ankle hardly can, and a
        // sole holds little against turning: the reaction would spin the foot on the ground).
        if (!swingLeg) muscle_[fo].axisShare = glm::vec3(T.ankleRoll, 1.0f, T.ankleYaw);
        // The stance hip turns the pelvis about the leg only weakly: whatever yaw it puts on the
        // pelvis it also puts on the leg, and so on the foot. The pelvis's yaw is held by the
        // postural support instead.
        if (!swingLeg && T.stanceHoldsPelvis) muscle_[th].axisShare.x = T.hipTwist;
    }
    {
        // The trunk gives while the body reacts: softer, and under-damped so that it swings back.
        const float give = Saturate(std::max(react_, fe));
        const float hz = glm::mix(T.trunkHz, T.trunkGiveHz, give), ratio = glm::mix(1.0f, T.trunkGiveDamping, give);
        muscle_[Ragdoll::Spine] = {hz, ratio, T.spine * s};
        muscle_[Ragdoll::Torso] = {hz, ratio, T.chest * s};
    }
    muscle_[Ragdoll::Head]  = {T.neckHz, 1.0f, T.neck * std::max(s, 0.5f)};
    for (int sd = 0; sd < 2; ++sd) {
        // Reacting arms pull faster than arms that hang.
        // (Under-damped: they swing. The arm holding a wound is firm.)
        const bool  holds = sd == guardSide && guard > 0.3f;
        // (Just landed from a drop, the arms come down from where they were, not at once.)
        const float settle = landing_ > 0.0f ? Saturate(1.0f - landing_ / 0.6f) : 1.0f;
        const float armHz  = holds ? 6.0f : glm::mix(1.6f, glm::mix(T.armHz, T.armReactHz, Saturate(react_)), settle);
        // (An arm brought in to cover a blow is placed, not swung: damped like the arm on a wound, in
        // and back down, and the wrist firm. The elbow folds 30 -> 96 deg and back in 0.4 s: under-
        // damped it overshot to 9 deg on the way down, and the wrist at 5 Hz rang with it, the hand
        // flapping 4 times in 0.5 s, 20-28 deg, while its target held still; at 10 Hz, still 8 deg.)
        const float cover    = hitFlex_[sd] > 0.0f ? Saturate((T.hitFlexHold + T.hitFlexOut + 0.35f - hitFlexT_[sd]) / 0.3f) : 0.0f;
        const float armRatio = holds ? 1.0f : glm::mix(glm::mix(1.0f, T.armGiveDamping, Saturate(react_)), 1.0f, cover);
        muscle_[sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR] = {armHz, armRatio, T.shoulder * std::max(s, 0.4f)};
        muscle_[sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR]   = {armHz, armRatio, T.elbow * std::max(s, 0.4f)};
        muscle_[sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR]         = {glm::mix(armHz, std::max(armHz, 14.0f), cover), 1.0f, T.wrist};
    }

    // Steady again?
    // (Not while a hand is still going to a wound, nor with the arms still out.)
    // (Nor on a stance a person would not stand at ease on, while a step can still square it up:
    // the animation would take over with the feet where the stumble left them.)
    const float spin    = std::max(glm::length(rd_->PartAngularVelocity(Ragdoll::Pelvis)), glm::length(rd_->PartAngularVelocity(Ragdoll::Torso)));
    const bool  squared = postures_ >= T.posturesMax || glm::length(XZ(footPose(kLeft).pos) - standBeside(kLeft)) <= T.postureOff;
    bool steady = plantedCount == 2 && !swing_.on && !shift_.on && squared && glm::length(st_.comVel) < T.recoverSpeed && (spin < T.recoverSpin) &&
                  st_.tilt < T.recoverTilt && st_.captureOut < 0.0f && knock_ < 0.4f && react_ < 0.2f && !(wound_ >= 0 && woundTime_ < 2.0f) &&
                  stagger_ < 0.05f;
    steadyTime_ = steady ? steadyTime_ + dt : 0.0f;
}

// --------------------------------------------------------------------------------------------
// Fall: protect the body
// --------------------------------------------------------------------------------------------
void ActiveBody::UpdateFall(float dt) {
    (void)dt;
    const ActiveBodyTuning& T = tuning;
    const auto&             m = sk_->Map();
    // Down: lying on the ground.
    for (int p : {Ragdoll::Pelvis, Ragdoll::Spine, Ragdoll::Torso, Ragdoll::Head, Ragdoll::HandL, Ragdoll::HandR, Ragdoll::ForeArmL, Ragdoll::ForeArmR,
                  Ragdoll::UpperArmL, Ragdoll::UpperArmR}) {
        if (st_.touching[p] && st_.firstGroundPart < 0) {
            st_.firstGroundPart = p;
            st_.handsFirst      = Ragdoll::IsArm(p);
        }
    }
    // Still in the air (it puts the hands out before a landing it cannot take on the feet): the
    // speed it will land with, as the airborne behaviour keeps it.
    bool inAir = true;
    for (int p = 0; p < Ragdoll::PartCount; ++p) inAir = inAir && !st_.supported[p] && !st_.touching[p];
    if (inAir && st_.comVel.y < 0.0f) st_.impactSpeed = -st_.comVel.y;
    glm::vec3 v = XZ(st_.comVel);
    if (glm::length(v) > 0.4f) fallDir_ = glm::normalize(v);
    else {
        glm::vec3 lean = XZ(rd_->BoneWorld(Ragdoll::Torso).pos - rd_->BoneWorld(Ragdoll::Pelvis).pos);
        if (glm::length(lean) > 0.05f) fallDir_ = glm::normalize(lean);
    }
    const glm::vec3 fwd = YawQuat(facing_) * kFwd, left = YawQuat(facing_) * kX;
    const float     along = glm::dot(fallDir_, fwd);
    const bool      back  = along < -0.5f;
    // Down: lying on the ground. Going back, the seat comes first and the arms and the stomach
    // muscles still have the rest of the fall to take: not over until the back or the head is down,
    // or a moment after sitting.
    seated_ = st_.supported[Ragdoll::Pelvis] ? seated_ + dt : seated_;
    const bool trunkDown = back ? st_.supported[Ragdoll::Torso] || st_.supported[Ragdoll::Head] || seated_ > 0.45f
                                : st_.touching[Ragdoll::Pelvis] || st_.touching[Ragdoll::Spine] || st_.touching[Ragdoll::Torso] || st_.touching[Ragdoll::Head];
    if ((trunkDown && st_.modeTime > 0.15f) || (st_.hipsHeight < 0.35f && glm::length(st_.comVel) < 0.5f && !back) || st_.modeTime > 4.0f) {
        SetMode(BodyMode::Ground);
        UpdateGround(dt);
        return;
    }
    const Xform placeA = PlaceOnActualHips();
    const float groundY = st_.com.y - st_.fallHeight;
    // Hands to where the body will land.
    Pose               ap = tp_;
    std::vector<Xform> ag = tg_;
    // The arms are aimed from the chest as it is: falling, it turns far from the hips' own frame,
    // and aimed from there the hands never got to where they were sent.
    const Xform     chest = rd_->BoneWorld(Ragdoll::Torso);
    const glm::quat R     = glm::normalize(chest.rot * glm::conjugate(refG_[m.chest].rot));
    const Xform     placeC{chest.pos - R * refG_[m.chest].pos, R};
    glm::vec3 handN[2] = {kUp, kUp};
    // A crate the falling body has knocked is still something to put the hands on: only a thing
    // going faster than this (thrown, falling past) is not. (At the ground ray's own 0.3 m/s, the
    // hands aimed through a table-high crate the body had just bumped, 0.76 m down to the floor.)
    constexpr float kHandProp = 1.5f;
    for (int sd = 0; sd < 2; ++sd) {
        float     sgn = sd == kLeft ? 1.0f : -1.0f;
        glm::vec3 hand;
        if (back) {
            // Down behind the seat: where the hips will come down, a forearm further back.
            const glm::vec3 hips  = rd_->BoneWorld(Ragdoll::Pelvis).pos;
            const float     tLand = std::clamp((hips.y - groundY - 0.15f) / std::max(-st_.comVel.y, 1.0f), 0.0f, 0.35f);
            hand                  = XZ(hips) + v * tLand + fallDir_ * 0.30f + left * (0.32f * sgn);
            hand.y                = groundY + 0.03f;
            glm::vec3 under;
            if (GroundBelow(glm::vec3(hand.x, hips.y, hand.z), 3.0f, under, &handN[sd], kHandProp)) hand.y = under.y + 0.03f;
        } else {
            // The arm on the side it is going to (both, going forwards) goes to the ground under
            // where that shoulder will come down, a little beyond it; the other comes across in
            // front of the chest.
            // (Within an arm's reach of where the shoulder will be: a hand aimed 0.4 m ahead of it
            // met the ground only once the shoulder was 0.25 m up, the arm folded, and the chest
            // came down at 4 m/s as if there were no arms. Nearly under the shoulder, an arm of
            // 0.49 m meets the ground nearly straight and takes the weight: chest 3.2 m/s, no arms
            // 4.1. Aimed 0.05/0.11/0.18 m ahead: 3.2/3.5/3.8; for a shoulder 0.45 m up, 3.4.)
            const glm::vec3 shoulder = rd_->BoneWorld(sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR).pos;
            const float     tLand    = std::clamp((shoulder.y - groundY - T.catchShoulder) / std::max(-st_.comVel.y, 1.0f), 0.0f, 0.35f);
            const bool      nearArm  = glm::dot(left * sgn, fallDir_) > -0.3f;
            hand   = nearArm ? XZ(shoulder) + v * (tLand * 0.6f) + fallDir_ * T.catchAhead + fwd * (T.catchAhead * 0.4f) : XZ(st_.com) + v * tLand + fwd * 0.30f;
            hand.y = groundY + 0.03f;
            // On the ground under that hand (a step, a kerb, a slope), not the ground under the body.
            glm::vec3 under;
            if (GroundBelow(glm::vec3(hand.x, shoulder.y, hand.z), 3.0f, under, &handN[sd], kHandProp)) hand.y = under.y + 0.03f;
        }
        st_.handTarget[sd] = hand;
        st_.handReach[sd]  = true;
        ArmTo(ap, ag, placeC, sd, hand, back ? fallDir_ * 0.6f + left * (0.8f * sgn) : -fallDir_ * 0.4f + left * sgn - kUp * 0.3f);
    }
    // Going back, a person folds: hips and knees bend to bring the seat down first and soften it,
    // the trunk curls forward and keeps the back and the head up off the ground. Otherwise the
    // knees give a little and the back curls.
    for (int sd = 0; sd < 2; ++sd) {
        Bend(tp_, tg_, m.thigh[sd], kX, back ? -1.35f : -0.45f);
        Bend(tp_, tg_, m.calf[sd], kX, back ? 1.6f : 0.8f);
    }
    if (back) {
        Bend(tp_, tg_, m.spineChain.empty() ? m.chest : m.spineChain.front(), kX, 0.30f);
        Bend(tp_, tg_, m.chest, kX, 0.35f);
    } else {
        Bend(tp_, tg_, m.chest, kX, 0.25f);
    }
    PartTargets(placeA, tg_, {Ragdoll::Pelvis, Ragdoll::Spine, Ragdoll::Torso, Ragdoll::Head, Ragdoll::UpperArmL, Ragdoll::UpperArmR, Ragdoll::ForeArmL,
                              Ragdoll::ForeArmR, Ragdoll::HandL, Ragdoll::HandR, Ragdoll::ThighL, Ragdoll::ThighR, Ragdoll::CalfL, Ragdoll::CalfR,
                              Ragdoll::FootL, Ragdoll::FootR});
    for (int sd = 0; sd < 2; ++sd) {
        const int parts[3] = {sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR, sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR,
                              sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR};
        const int bones[3] = {m.upperArm[sd], m.lowerArm[sd], m.hand[sd]};
        for (int i = 0; i < 3; ++i) target_[parts[i]] = rd_->BodyRotFromBone(parts[i], placeC.rot * ag[static_cast<size_t>(bones[i])].rot);
        // A hand on the ground holds the arm as it was when it met it: the arm takes the weight,
        // and folds only as its strength gives (armGive). (Aimed at the ground each tick, the arm
        // bent as fast as the chest came down and took nothing: the chest landed at 4 m/s.)
        const bool down = st_.touching[parts[2]] || st_.touching[parts[1]];
        if (T.armHold && alive_ && down && !armHeld_[sd]) {
            armHeld_[sd] = true;
            for (int i = 0; i < 2; ++i) armHold_[sd][i] = glm::conjugate(chest.rot) * rd_->BoneWorld(parts[i]).rot;
        }
        if (armHeld_[sd] && handDown_[sd] <= 0.0f && !down) armHeld_[sd] = false;
        if (armHeld_[sd])
            for (int i = 0; i < 2; ++i) target_[parts[i]] = rd_->BodyRotFromBone(parts[i], chest.rot * armHold_[sd][i]);
        // The palm to the ground as the hand nears it (doc 06 2.3, 04 2.2): within palmTime s or
        // palmGap m, laid on the ground's normal with the fingers along the fall and a little out,
        // the wrist firm. Eased in over 0.15 s: the aim turns up to a right angle.
        const Xform     hw  = rd_->BoneWorld(parts[2]);
        const float     gap = hw.pos.y - st_.handTarget[sd].y;
        const float     vy  = std::max(-rd_->PartVelocity(parts[2]).y, 0.1f);
        const bool      nearGround = alive_ && (gap < T.palmGap || gap / vy < T.palmTime);
        palmW_[sd]          = std::clamp(palmW_[sd] + (nearGround ? dt / 0.15f : -dt / 0.3f), 0.0f, 1.0f);
        st_.palmOn[sd]      = palmW_[sd];
        st_.handNormal[sd]  = handN[sd];
        st_.palmError[sd]   = -1.0f;
        if (palmW_[sd] > 0.0f && glm::length(handFinger_[sd]) > 0.5f) {
            const float     sgn     = sd == kLeft ? 1.0f : -1.0f;
            const glm::vec3 n       = handN[sd];
            const glm::vec3 fingers = SafeNormalize(fallDir_ + left * (0.35f * sgn) - n * glm::dot(fallDir_ + left * (0.35f * sgn), n), fallDir_);
            const glm::vec3 a = handFinger_[sd], b = handPalm_[sd], A = fingers, B = SafeNormalize(-n - A * glm::dot(-n, A), -n);
            const glm::mat3 local(a, b, glm::cross(a, b)), world(A, B, glm::cross(A, B));
            const glm::quat flat = glm::normalize(glm::quat_cast(world * glm::transpose(local)));
            const glm::quat ik   = placeC.rot * ag[static_cast<size_t>(bones[2])].rot;
            target_[parts[2]]    = rd_->BodyRotFromBone(parts[2], glm::normalize(glm::slerp(ik, flat, Smooth01(palmW_[sd]))));
            mode_[parts[2]]      = DriveKeepChild;
            if (palmW_[sd] > 0.5f) {
                const glm::vec3 faces = hw.rot * handPalm_[sd];
                st_.palmError[sd]     = Degrees(std::acos(std::clamp(glm::dot(faces, -n), -1.0f, 1.0f)));
            }
        }
    }
    // Head: chin in when falling backwards, up when falling forwards; held in the world.
    {
        const Xform chest = rd_->BoneWorld(Ragdoll::Torso);
        const glm::quat headFromChest = glm::conjugate(placeA.rot * tg_[m.chest].rot) * (placeA.rot * tg_[m.head].rot);
        float           nod = back ? 0.85f : -0.6f;
        const glm::quat cq   = chest.rot * glm::conjugate(refG_[m.chest].rot);
        const glm::vec3 axis = cq * kX;  // the chest's left axis
        // Going sideways the head tips away from the ground.
        const float     tip  = 0.55f * glm::dot(fallDir_, left);
        target_[Ragdoll::Head] = rd_->BodyRotFromBone(Ragdoll::Head, glm::angleAxis(tip, cq * kFwd) * glm::angleAxis(nod, axis) * chest.rot * headFromChest);
        mode_[Ragdoll::Head] = DriveKeepChild;
    }
    const float s = std::max(st_.strength, alive_ ? 0.5f : 0.0f);
    const float hold = back ? 2.0f : 1.0f;  // the stomach, hips and neck work hard to stay folded
    // The first moments of a fall: the muscles take up the new aims over 0.2 s (a hand whose aim
    // jumped to the ground went from rest to 43 rad/s in one tick).
    const float in = 0.35f + 0.65f * Smooth01(st_.modeTime / 0.2f);
    // The legs give out one after the other, not together: first the knee on the side the body is
    // going over to, then its hip, its ankle, and the other leg's a little later.
    const float lat = glm::dot(fallDir_, left);
    auto        giveOut = [&](int sd, float joint) {
        const float toward = std::abs(lat) < 0.2f ? 0.75f : ((sd == kLeft) == (lat > 0.0f) ? 1.0f : 0.5f);
        return 1.0f / (1.0f + T.legGiveRate * joint * toward * st_.modeTime);
    };
    for (int sd = 0; sd < 2; ++sd) {
        int  ua = sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR, fa = sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR,
            ha = sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR;
        // (Landing, the hand bounces: on the ground one tick, off the next. Taken as it came, the arm
        // got back between ticks what it gave, and gave nothing. On the ground until 0.1 s after
        // it last touched.)
        handDown_[sd] = st_.touching[ha] || st_.touching[fa] ? 0.1f : std::max(0.0f, handDown_[sd] - dt);
        bool touched  = handDown_[sd] > 0.0f;
        // On the ground the arm gives under the weight, a little at a time; off it, it comes back.
        // (Given at once, half the shoulder and a third of the elbow the tick the hand touched, the
        // arms folded like paper.) The elbow gives more than the shoulder.
        armStr_[sd]          = std::clamp(armStr_[sd] + (touched ? -T.armGive : T.armRegain) * dt, T.armFloor, 1.0f);
        st_.armStrength[sd]  = armStr_[sd];
        mode_[ua] = DriveKeepChild;
        muscle_[ua]      = {6.0f * in, 1.0f, T.shoulder * T.catchArms * s * armStr_[sd]};
        muscle_[fa]      = {6.0f * in, 1.0f, T.elbow * T.catchArms * s * armStr_[sd] * armStr_[sd]};
        // (A palm laid to the ground is held there: the wrist firm, as a hand that catches a fall.)
        muscle_[ha]      = palmW_[sd] > 0.0f ? Muscle{glm::mix(3.0f, 8.0f, palmW_[sd]), glm::mix(1.4f, 1.0f, palmW_[sd]), T.wrist * std::max(s, 0.6f)}
                                             : Muscle{3.0f, 1.4f, T.wrist * s};
        int th = sd == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR, ca = sd == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR,
            fo = sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR;
        muscle_[th] = {back ? 5.0f : 4.0f, 1.0f, T.hip * 0.35f * hold * s * giveOut(sd, 0.7f)};
        // (Damped: legs that take a landing give, they do not spring back.)
        muscle_[ca] = {3.0f, 1.6f, T.knee * 0.3f * s * giveOut(sd, 1.0f)};
        muscle_[fo] = {4.0f, 1.0f, T.ankle * 0.3f * s * giveOut(sd, 0.5f)};
    }
    muscle_[Ragdoll::Spine] = {4.0f, 1.0f, T.spine * 0.45f * hold * s};
    muscle_[Ragdoll::Torso] = {4.0f, 1.0f, T.chest * 0.45f * hold * s};
    muscle_[Ragdoll::Head]  = {5.0f, 1.0f, T.neck * 2.0f * s};
}

// --------------------------------------------------------------------------------------------
// Airborne: a long fall
// --------------------------------------------------------------------------------------------
void ActiveBody::UpdateAirborne(float dt) {
    (void)dt;
    const ActiveBodyTuning& T = tuning;
    const auto&             m = sk_->Map();
    // Down: something under the body bears it. Brushing a wall on the way down is not landing (the
    // body used to take it as one, and kicked itself off the wall onto its back), nor is the head
    // or a hand catching the edge it is dropping from, with the ground still far below.
    const bool feet  = st_.supported[Ragdoll::FootL] || st_.supported[Ragdoll::FootR];
    bool       other = false;
    for (int p = 0; p < Ragdoll::PartCount; ++p)
        other = other || (st_.supported[p] && !(p == Ragdoll::FootL || p == Ragdoll::FootR) && st_.fallHeight < 0.8f);
    if (feet || other) {
        // Down. Feet first and upright: land on the legs and try to stand, however fast (the legs
        // brake what they can and give under the rest: StartLanding). Otherwise fall.
        // (Without landOn: only below 6.5 m/s, a shallow crouch, as before. Above it the body went
        // straight to falling at the touch, from 2 m up, the knees folding to 11 deg unbraked.)
        if (feet && !other && st_.tilt < T.landFeetTilt && alive_ && (T.landOn || -st_.comVel.y < 6.5f)) {
            if (T.landOn) {
                StartLanding(-st_.comVel.y);
            } else {
                crouch_  = std::clamp(-st_.comVel.y * 0.06f, 0.05f, 0.30f);
                landing_ = 0.6f;
            }
            SetMode(BodyMode::Balance);
        } else {
            SetMode(BodyMode::Fall);
        }
        return;
    }
    // Still in the air: the speed it will land with (the touching tick has already lost some;
    // falling, it only grows, and limbs flailing do not change it).
    st_.impactSpeed = -st_.comVel.y;
    const float tGround = st_.comVel.y < -0.5f ? (st_.fallHeight - refHips_ * 0.9f) / -st_.comVel.y : 9.0f;
    const bool  brace   = tGround < 0.25f;
    // About to come down pitched over further than the feet can take (shoved in the air, tipped
    // off an edge): it will be a fall, and a person sees it coming and puts the hands out to where
    // the shoulders will land, as falling over does. (Arms kept out to the sides for balance until
    // the touch, a body shoved forwards off 3 m came down on an upper arm and the chest.)
    if (T.landOn && alive_ && brace && st_.tilt > T.landFeetTilt) {
        SetMode(BodyMode::Fall);
        UpdateFall(dt);
        return;
    }
    const Xform placeA  = PlaceOnActualHips();
    const float t       = st_.modeTime;
    const float phase   = kTwoPi * 1.5f * t;
    // A drop of a metre or two (off a ledge, out of a climb) is no long fall: the legs go under
    // the body ready to give, the arms come out to the sides for balance and the eyes go down.
    // (Landing on the feet, any drop a person would take on the legs: from landReady down, the legs
    // are got under the body from the start, not wheeled and then swung under it at the last moment.)
    const bool shortDrop = st_.fallHeight < T.highFall + refHips_ || (T.landOn && st_.fallHeight < T.landReady);
    // The last moment before the feet touch, the legs reach down for the ground nearly straight, as
    // a person's do: the whole of the squat is then left to brake the landing. (Touching with the
    // knees bent 31 deg, the hips were already 0.2 m down, and 0.29 m of squat was left to stop
    // 6 m/s in.)
    const float reach = T.landOn ? Saturate(1.0f - tGround / std::max(T.landLegsAt, 1e-3f)) : 0.0f;
    const float thighBend = glm::mix(-0.30f, -0.10f, reach), calfBend = glm::mix(0.55f, 0.25f, reach);
    if (shortDrop) {
        for (int sd = 0; sd < 2; ++sd) {
            const float side = sd == kLeft ? 1.0f : -1.0f;
            Bend(tp_, tg_, m.upperArm[sd], kFwd, side * 0.75f);
            // (Out to the sides more than forward when landing: arms swung forward turn the trunk
            // back.)
            Bend(tp_, tg_, m.upperArm[sd], kX, T.landOn ? -0.15f : -0.45f);
            Bend(tp_, tg_, m.lowerArm[sd], sd == kLeft ? -kUp : kUp, 0.45f);
            Bend(tp_, tg_, m.thigh[sd], kX, thighBend);
            Bend(tp_, tg_, m.calf[sd], kX, calfBend);
        }
        Bend(tp_, tg_, m.head, kX, 0.30f);
    } else if (!brace) {
        // Arms wheel (forward circles), legs pedal.
        for (int sd = 0; sd < 2; ++sd) {
            float off = sd == kLeft ? 0.0f : kPi;
            Bend(tp_, tg_, m.upperArm[sd], kX, -1.1f + 0.9f * std::sin(phase + off));
            Bend(tp_, tg_, m.lowerArm[sd], sd == kLeft ? -kUp : kUp, 0.5f);
            Bend(tp_, tg_, m.thigh[sd], kX, -0.55f - 0.45f * std::sin(phase * 0.9f + off));
            Bend(tp_, tg_, m.calf[sd], kX, 0.7f + 0.5f * std::sin(phase * 0.9f + off + 1.2f));
        }
    } else {
        for (int sd = 0; sd < 2; ++sd) {
            Bend(tp_, tg_, m.upperArm[sd], kX, -0.9f);
            Bend(tp_, tg_, m.thigh[sd], kX, glm::mix(-0.35f, -0.10f, reach));
            Bend(tp_, tg_, m.calf[sd], kX, calfBend);
        }
    }
    // Keep upright in the world: the abdomen holds its world orientation (upright, facing).
    const Xform placeD = PlaceAt(rd_->BoneWorld(Ragdoll::Pelvis).pos, YawQuat(facing_));
    PartTargets(placeA, tg_, {Ragdoll::Pelvis, Ragdoll::Torso, Ragdoll::UpperArmL, Ragdoll::UpperArmR, Ragdoll::ForeArmL, Ragdoll::ForeArmR, Ragdoll::HandL,
                              Ragdoll::HandR, Ragdoll::ThighL, Ragdoll::ThighR, Ragdoll::CalfL, Ragdoll::CalfR, Ragdoll::FootL, Ragdoll::FootR});
    PartTargets(placeD, tg_, {Ragdoll::Spine, Ragdoll::Head});
    mode_[Ragdoll::Spine] = DriveKeepChild;
    mode_[Ragdoll::Head] = DriveKeepChild;
    // (Bracing for a long drop that comes down near upright, the legs too: someone who stepped or
    // was pushed off a roof still lands on the feet, and takes it on them as far as they can.)
    // (Landing on the feet with the trunk near upright, the legs are aimed from the hips as they
    // are: aimed down in the world as well, legs and trunk pulled against each other, and with
    // nothing to push on the legs won: swung under the body in the last 0.2 s, they turned the
    // trunk back 35 deg.)
    const bool legsFromHips = T.landOn && st_.tilt < T.landLegsWorldAt;
    if (!legsFromHips && (shortDrop || (T.landOn && brace && st_.tilt < 50.0f))) {
        // The legs point down in the world however the trunk is tipped: feet first.
        // (Under the centre of mass, not under the hips, and as far ahead of it as the body is
        // moving: where it would come to rest over them. With the trunk leaning back 15 deg in the
        // air, feet put down under the hips left the weight 9 cm behind them; the braking then
        // threw the trunk back further, and the body sat down behind its feet at 2 to 3.5 m.)
        Xform placeL = placeD;
        if (T.landOn) {
            const glm::vec3 hip    = placeD.pos;
            // (A leg's length below the hips: the angle is the one the leg takes as the foot touches.)
            const glm::vec3 under  = XZ(st_.com + st_.comVel * T.landLead) + glm::vec3(0.0f, hip.y - refHips_, 0.0f);
            glm::vec3       dir    = SafeNormalize(under - hip, -kUp);
            const float     ang    = std::acos(std::clamp(-dir.y, -1.0f, 1.0f));
            const float     most   = Radians(T.landLegsLean);
            if (ang > most) {
                const glm::vec3 across = SafeNormalize(XZ(dir), kFwd);
                dir                    = -kUp * std::cos(most) + across * std::sin(most);
            }
            placeL.rot = glm::normalize(FromTo(-kUp, dir) * placeD.rot);
        }
        PartTargets(placeL, tg_, {Ragdoll::ThighL, Ragdoll::ThighR, Ragdoll::CalfL, Ragdoll::CalfR, Ragdoll::FootL, Ragdoll::FootR});
        mode_[Ragdoll::ThighL] = mode_[Ragdoll::ThighR] = DriveKeepChild;
    }
    const float s = alive_ ? std::max(st_.strength, 0.5f) : 0.0f;
    for (int sd = 0; sd < 2; ++sd) {
        muscle_[sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR] = {5.0f, 0.8f, T.shoulder * s};
        muscle_[sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR]   = {5.0f, 0.8f, T.elbow * s};
        muscle_[sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR]         = {4.0f, 1.0f, T.wrist * s};
        muscle_[sd == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR]       = {5.0f, 0.8f, T.hip * 0.6f * s};
        muscle_[sd == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR]         = {5.0f, 0.8f, T.knee * 0.6f * s};
        muscle_[sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR]         = {4.0f, 1.0f, T.ankle * 0.4f * s};
    }
    muscle_[Ragdoll::Spine] = {3.0f, 1.0f, T.spine * 0.5f * s};
    muscle_[Ragdoll::Torso] = {3.0f, 1.0f, T.chest * 0.5f * s};
    muscle_[Ragdoll::Head]  = {4.0f, 1.0f, T.neck * s};
    // Getting ready to land on the feet, the trunk is held firm, as a person braces: at half
    // strength and 3 Hz the arms and legs swinging into place bent it 20 to 40 deg off its aim
    // (walked off a 2.5 m wall, it came down leaning 28 deg and went over at the touch).
    if (T.landOn && alive_ && shortDrop) {
        muscle_[Ragdoll::Spine] = {T.trunkHz, 1.0f, T.spine * s};
        muscle_[Ragdoll::Torso] = {T.trunkHz, 1.0f, T.chest * s};
    }
}

// --------------------------------------------------------------------------------------------
// Ground: lying down, alive
// --------------------------------------------------------------------------------------------
void ActiveBody::UpdateGround(float dt) {
    const ActiveBodyTuning& T = tuning;
    if (!alive_) {
        SetMode(BodyMode::Limp);
        UpdateLimp(dt);
        return;
    }
    const auto& m = sk_->Map();
    if (match_) {
        // Getting ready to rise: every part goes to the pose the get-up starts from. The trunk
        // cannot turn itself over with joint muscles alone (nothing to push against but the
        // floor), so the postural torque rolls it, as a person rolls onto their back with a push
        // of a shoulder and a hip.
        match_ = false;
        for (int p = 0; p < Ragdoll::PartCount; ++p) {
            target_[p]  = rd_->BodyRotFromBone(p, matchRot_ * matchG_[static_cast<size_t>(rd_->Parts()[static_cast<size_t>(p)].bone)].rot);
            float strength = Ragdoll::IsLeg(p) ? (p == Ragdoll::ThighL || p == Ragdoll::ThighR ? T.hip : p == Ragdoll::CalfL || p == Ragdoll::CalfR ? T.knee : T.ankle)
                             : p == Ragdoll::Spine ? T.spine : p == Ragdoll::Torso ? T.chest : p == Ragdoll::Head ? T.neck
                             : (p == Ragdoll::UpperArmL || p == Ragdoll::UpperArmR) ? T.shoulder : (p == Ragdoll::ForeArmL || p == Ragdoll::ForeArmR) ? T.elbow : T.wrist;
            muscle_[p]  = {2.2f, 1.1f, strength * 0.45f};
            // (The legs only ease over: at the trunk's share they pushed off the floor and threw the
            // hips half a metre up as the body turned.)
            if (Ragdoll::IsLeg(p)) muscle_[p] = {1.6f, 1.3f, strength * 0.18f, 1.0f};
            if (p == Ragdoll::UpperArmL || p == Ragdoll::UpperArmR) muscle_[p] = {2.0f, 1.3f, 22.0f, 2.0f};
            if (p == Ragdoll::ForeArmL || p == Ragdoll::ForeArmR) muscle_[p] = {2.0f, 1.3f, 12.0f, 1.5f};
            if (p == Ragdoll::HandL || p == Ragdoll::HandR) muscle_[p] = {1.5f, 1.6f, strength * 0.6f, 3.0f};
        }
        // While the body is still rolling over, the arms are kept in by the sides, as a person
        // turning over keeps them; held out as the get-up starts, they swung over the top.
        if (matchOff_ > 0.45f) {
            const glm::quat chestTurn = matchRot_ * matchG_[static_cast<size_t>(m.chest)].rot * glm::conjugate(refG_[m.chest].rot);
            for (int sd = 0; sd < 2; ++sd) {
                const int parts[3] = {sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR, sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR,
                                      sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR};
                const int bones[3] = {m.upperArm[sd], m.lowerArm[sd], m.hand[sd]};
                for (int i = 0; i < 3; ++i) target_[parts[i]] = rd_->BodyRotFromBone(parts[i], chestTurn * refG_[static_cast<size_t>(bones[i])].rot);
            }
        }
        support_ = 1.1f;
        return;
    }
    // Some tone around the pose the body is in (it settles, it does not bend into a doll).
    for (int p = 0; p < Ragdoll::PartCount; ++p) target_[p] = rd_->PartPose(p).rot;
    // A hand on the wound.
    if (wound_ >= 0 && woundTime_ < 8.0f && !Ragdoll::IsArm(wound_)) {
        glm::vec3 at  = rd_->PartPose(wound_).Apply(woundLocal_);
        int       sd  = Ragdoll::SideOf(wound_) == kRight ? kRight : kLeft;
        const float armLen = glm::length(refG_[m.lowerArm[sd]].pos - refG_[m.upperArm[sd]].pos) + glm::length(refG_[m.hand[sd]].pos - refG_[m.lowerArm[sd]].pos);
        // (Out of reach, a calf with the leg straight, the arm was driven at its full strength towards
        // a point it could not get to and thrashed for seconds.)
        const bool  reach  = glm::distance(rd_->BoneWorld(sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR).pos, at) < 0.92f * armLen;
        const Xform placeA = PlaceOnActualHips();
        Pose               p = ref_;
        std::vector<Xform> g;
        ComputeGlobals(*sk_, p, g);
        // The arm chain from the actual chest.
        const Xform chest = rd_->BoneWorld(Ragdoll::Torso);
        Xform       placeC{chest.pos - (glm::normalize(chest.rot * glm::conjugate(refG_[m.chest].rot))) * refG_[m.chest].pos,
                     glm::normalize(chest.rot * glm::conjugate(refG_[m.chest].rot))};
        (void)placeA;
        ArmTo(p, g, placeC, sd, at, kUp * 0.3f - (chest.rot * glm::conjugate(refG_[m.chest].rot) * kFwd));
        int ua = sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR, fa = sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR;
        if (reach) {
            target_[ua] = rd_->BodyRotFromBone(ua, placeC.rot * g[m.upperArm[sd]].rot);
            target_[fa] = rd_->BodyRotFromBone(fa, placeC.rot * g[m.lowerArm[sd]].rot);
            mode_[ua] = DriveKeepChild;
            muscle_[ua]      = {2.0f, 1.2f, T.shoulder * 0.5f};
            muscle_[fa]      = {2.0f, 1.2f, T.elbow * 0.5f};
        }
    }
    writhe_ += dt;
    // The instant the trunk lands the limbs are not held: no muscle stops an arm or a leg that
    // is still coming down at a few metres a second in a tenth of a second (held from the first
    // tick, a hand in the air stopped there and a leg froze where it was as the back hit the
    // floor). They carry on with the speed they had, land, come back up a little and settle; the
    // tone that keeps the body from lying like a doll comes in over the half second after.
    const float settle = glm::smoothstep(0.08f, 0.60f, st_.modeTime);
    const float tone   = T.groundTone * glm::mix(0.12f, 1.0f, settle);
    for (int p = 0; p < Ragdoll::PartCount; ++p) {
        if (muscle_[p].maxTorque > 0.0f) continue;
        float strength = Ragdoll::IsLeg(p) ? (p == Ragdoll::ThighL || p == Ragdoll::ThighR ? T.hip : p == Ragdoll::CalfL || p == Ragdoll::CalfR ? T.knee : T.ankle)
                         : p == Ragdoll::Spine ? T.spine : p == Ragdoll::Torso ? T.chest : p == Ragdoll::Head ? T.neck
                         : (p == Ragdoll::UpperArmL || p == Ragdoll::UpperArmR) ? T.shoulder : (p == Ragdoll::ForeArmL || p == Ragdoll::ForeArmR) ? T.elbow : T.wrist;
        // (Nothing but a resistance to moving, since the aim is where the part is: it was that of a
        // muscle at 2 Hz, 25 a second and more, and a limb that landed stopped within two ticks.)
        muscle_[p] = {0.0f, 0.0f, strength * tone * 0.5f, glm::mix(0.7f, 5.0f, settle)};
        muscle_[p].still = true;
    }
}

// --------------------------------------------------------------------------------------------
// Limp: dead
// --------------------------------------------------------------------------------------------
void ActiveBody::UpdateLimp(float dt) {
    const ActiveBodyTuning& T = tuning;
    const auto&             m = sk_->Map();
    deathTime_ += dt;
    // Dead: no muscle pulls. Not a fading one either (the strength used to drain over half a second,
    // the legs drawn into a bend and the back into a curl meanwhile: a body that still did
    // something after it had died). From the instant of death the body is weight on its joints,
    // and all that is left in a joint is that it does not swing freely (a few newton metres that
    // only ever oppose its movement: cartilage and tissue, not strength).
    (void)m;
    // By the joint (ActiveBodyTuning::limpResist): what stiffens a hip or the back would hold a
    // wrist or an ankle rigid (a hand weighs under half a kilo: 6 N m stopped it in a tick, and it
    // landed like a board on the end of the forearm instead of flopping over).
    // Each joint aims where it is (nothing pulls it anywhere), kept off its hard stops by the
    // tissue at the end of its range (limpEnd: a spring that acts only within limpEndZone of them).
    for (int p = 0; p < Ragdoll::PartCount; ++p) {
        // (Damping 1 a second: a dead arm let go swings two or three times before it hangs still.
        // At 4, twice that as the joint takes it, a limb lost half its speed in a tenth of a second
        // and the body came down in one piece.)
        target_[p]         = rd_->PartPose(p).rot;
        mode_[p]           = DriveLocal;
        const bool tissue  = T.limpEnd[p] > 0.0f && T.limpEndHz > 0.0f;
        muscle_[p]         = {tissue ? T.limpEndHz : 0.0f, T.limpEndRatio, T.limpResist[p] + T.limpEnd[p], T.limpDamping};
        muscle_[p].still   = true;
        muscle_[p].endZone = tissue ? T.limpEndZone : 0.0f;
    }
}

}  // namespace loco
