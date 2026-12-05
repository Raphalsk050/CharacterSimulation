// CharacterUpper.cpp - the upper body over a weapon: how it is carried, the sway of walking with
// it and the aim offsets. Everything here is rotation only, applied above the hips.
#include "character/Character.h"

namespace loco {

namespace {

const char* const kSwayDir[4] = {"f", "l", "b", "r"};  // angle = index * 90 degrees, towards +X

// Where in a looping gait clip the shared phase falls (0 = the left foot plants).
float GaitTime(const Clip& c, float phase, int stride, float freeTime) {
    if (c.strideTime <= 0.0f) return freeTime;
    const float cycles = c.duration / c.strideTime;
    const int   n      = std::max(1, static_cast<int>(std::lround(cycles)));
    const int   k      = ((stride % n) + n) % n;
    return (c.phaseOffset + (phase + static_cast<float>(k)) / cycles) * c.duration;
}

// How much each of the four directions (forward, left, back, right) has of a velocity (x, z).
void DirectionShares(const glm::vec2& vel, float share[4]) {
    const float angle = glm::length(vel) > 1e-3f ? std::atan2(vel.x, vel.y) : 0.0f;
    float       total = 0.0f;
    for (int d = 0; d < 4; ++d) {
        const float c = std::max(0.0f, std::cos(angle - static_cast<float>(d) * 0.5f * kPi));
        total += share[d] = c * c;
    }
    for (int d = 0; d < 4; ++d) share[d] /= std::max(total, 1e-4f);
}

}  // namespace

std::vector<int> Character::UpperBones() const {
    const auto&      m = sk_->Map();
    std::vector<int> out = m.spineChain;
    out.insert(out.end(), m.neckChain.begin(), m.neckChain.end());
    for (int s = 0; s < 2; ++s)
        for (int b : {m.clavicle[s], m.upperArm[s], m.lowerArm[s], m.hand[s]})
            if (b >= 0) out.push_back(b);
    return out;
}

void Character::BuildArmedLayers() {
    const auto&            m     = sk_->Map();
    const std::vector<int> upper = UpperBones();
    const int              nb    = sk_->Count();
    Pose                   p;
    std::vector<Xform>     g;
    for (int k = 1; k < 3; ++k) {
        const std::string w = k == static_cast<int>(WeaponKind::Rifle) ? "rifle" : "pistol";
        // --- The sway of each armed walk, and of the armed run (stance 2) -------------------
        for (int stance = 0; stance < 3; ++stance) {
            for (int d = 0; d < 4; ++d) {
                sway_[k][stance][d] = Clip{};
                const std::string slot = stance == 2 ? w + "_carry_run" + (d == 0 ? std::string() : std::string("_") + kSwayDir[d]) : w + (stance ? "_crouch_walk_" : "_walk_") + kSwayDir[d];
                const Clip*       c    = anims_->Get(slot.c_str());
                if (!c || !c->Valid() || c->boneCount != nb || m.spineChain.empty()) continue;
                // The lowest spine bone takes the pelvis's turn with it: the walk twists the
                // trunk from the hips, which here belong to the legs' own clip.
                std::vector<glm::quat> q(static_cast<size_t>(c->frames) * nb, kQuatIdentity);
                for (int f = 0; f < c->frames; ++f) {
                    const glm::quat* r = &c->rot[static_cast<size_t>(f) * nb];
                    p.SetBind(*sk_);
                    for (int i = 0; i < nb; ++i) p.local[i].rot = r[i];
                    ComputeGlobals(*sk_, p, g);
                    for (int b : upper) q[static_cast<size_t>(f) * nb + b] = b == m.spineChain.front() ? g[m.hips].rot * r[b] : r[b];
                }
                Clip delta = *c;
                std::fill(delta.rot.begin(), delta.rot.end(), kQuatIdentity);
                for (int b : upper) {
                    const glm::quat first = q[static_cast<size_t>(b)];
                    glm::quat       sum(0.0f, 0.0f, 0.0f, 0.0f);
                    for (int f = 0; f < c->frames; ++f) {
                        const glm::quat r = q[static_cast<size_t>(f) * nb + b];
                        sum               = sum + (glm::dot(r, first) < 0.0f ? -r : r);
                    }
                    const glm::quat back = glm::conjugate(glm::normalize(sum));
                    for (int f = 0; f < c->frames; ++f) delta.rot[static_cast<size_t>(f) * nb + b] = glm::normalize(back * q[static_cast<size_t>(f) * nb + b]);
                }
                sway_[k][stance][d] = std::move(delta);
            }
        }
        // --- The aim offsets, aimed and from the hip -----------------------------------------
        for (int set = 0; set < 2; ++set) {
        AimGrid& grid = set ? hipGrid_[k] : aimGrid_[k];
        grid          = AimGrid{};
        const std::string aimed[3][3] = {{"_ao_rd", "_aim_down", "_ao_ld"}, {"_ao_rc", "_ao_cc", "_ao_lc"}, {"_ao_ru", "_aim_up", "_ao_lu"}};
        const std::string hip[3][3]   = {{"_hip_ao_rd", "_hip_ao_cd", "_hip_ao_ld"}, {"_hip_ao_rc", "_hip_ao_cc", "_hip_ao_lc"}, {"_hip_ao_ru", "_hip_ao_cu", "_hip_ao_lu"}};
        const auto&       names       = set ? hip : aimed;
        Pose              poses[3][3];
        float             yaw[3][3]{}, pitch[3][3]{};
        bool              all = true;
        for (int py = 0; py < 3; ++py) {
            for (int yy = 0; yy < 3; ++yy) {
                const Clip* c = anims_->Get((w + names[py][yy]).c_str());
                if (!c) {
                    all = false;
                    continue;
                }
                c->Sample(0.0f, poses[py][yy], *sk_);
                ComputeGlobals(*sk_, poses[py][yy], g);
                const glm::vec3 dir = (g[m.hand[kRight]].rot * weaponRotInHand_[k]) * kFwd;
                yaw[py][yy]         = std::atan2(dir.x, dir.z);
                pitch[py][yy]       = std::asin(std::clamp(dir.y, -1.0f, 1.0f));
            }
        }
        if (!all) continue;
        for (int py = 0; py < 3; ++py) {
            for (int yy = 0; yy < 3; ++yy) {
                grid.turn[py][yy].assign(static_cast<size_t>(nb), kQuatIdentity);
                for (int b : upper) grid.turn[py][yy][static_cast<size_t>(b)] = glm::normalize(glm::conjugate(poses[1][1].local[b].rot) * poses[py][yy].local[b].rot);
            }
        }
        // What the poses point at, from the level one; a side that measures too small for its
        // name (a source read differently) counts as the usual quarter turn.
        for (int i : {0, 2}) {
            const float sign = i == 2 ? 1.0f : -1.0f;
            const float y    = WrapAngle(yaw[1][i] - yaw[1][1]);
            const float t    = pitch[i][1] - pitch[1][1];
            grid.yaw[i]      = y * sign > Radians(25.0f) ? y : sign * Radians(90.0f);
            grid.pitch[i]    = t * sign > Radians(25.0f) ? t : sign * Radians(80.0f);
        }
        grid.ok = true;
        }
    }
    // --- The one-handed pistol sweeps --------------------------------------------------------
    // Played by the aim's pitch, not by time: each frame's pitch, measured as the grids measure
    // theirs, and the run of frames about the level one over which it only goes down. (ALS's goes
    // from 68 degrees up to 68 down over a second; at its ends the arm goes on over the head.)
    for (int i = 0; i < 2; ++i) {
        HipSweep&   sw = hipSweep_[i];
        const Clip* c  = anims_->Get(i ? "pistol_hip_crouch" : "pistol_hip");
        sw             = HipSweep{};
        if (!c || c->loop || c->frames < 3) continue;
        Pose               pose;
        std::vector<Xform> gs;
        for (int f = 0; f < c->frames; ++f) {
            c->Sample(c->duration * static_cast<float>(f) / static_cast<float>(c->frames - 1), pose, *sk_);
            ComputeGlobals(*sk_, pose, gs);
            const glm::vec3 dir = (gs[m.hand[kRight]].rot * weaponRotInHand_[static_cast<int>(WeaponKind::Pistol)]) * kFwd;
            sw.pitch.push_back(std::asin(std::clamp(dir.y, -1.0f, 1.0f)));
        }
        int level = 0;
        for (int f = 1; f < c->frames; ++f)
            if (std::abs(sw.pitch[static_cast<size_t>(f)]) < std::abs(sw.pitch[static_cast<size_t>(level)])) level = f;
        sw.lo = sw.hi = level;
        while (sw.lo > 0 && sw.pitch[static_cast<size_t>(sw.lo - 1)] > sw.pitch[static_cast<size_t>(sw.lo)]) --sw.lo;
        while (sw.hi + 1 < c->frames && sw.pitch[static_cast<size_t>(sw.hi + 1)] < sw.pitch[static_cast<size_t>(sw.hi)]) ++sw.hi;
        // (Not a sweep at all, one that does not go both ways from level: played as a clip.)
        if (sw.hi - sw.lo < 2 || sw.pitch[static_cast<size_t>(sw.lo)] < Radians(20.0f) || sw.pitch[static_cast<size_t>(sw.hi)] > -Radians(20.0f)) sw = HipSweep{};
    }
}

float Character::SweepTime(int which, float pitch) const {
    const HipSweep& sw = hipSweep_[which];
    const Clip*     c  = anims_->Get(which ? "pistol_hip_crouch" : "pistol_hip");
    if (sw.pitch.empty() || !c) return 0.0f;
    // (Beyond either end: held at it, the IK takes the rest.)
    float frame = static_cast<float>(pitch >= sw.pitch[static_cast<size_t>(sw.lo)] ? sw.lo : sw.hi);
    for (int f = sw.lo; f < sw.hi; ++f) {
        const float a = sw.pitch[static_cast<size_t>(f)], b = sw.pitch[static_cast<size_t>(f + 1)];
        if (pitch <= a && pitch >= b) {
            frame = static_cast<float>(f) + (a - pitch) / std::max(a - b, 1e-5f);
            break;
        }
    }
    return c->duration * frame / static_cast<float>(c->frames - 1);
}

glm::quat Character::GunInHand() const {
    const int k = static_cast<int>(equipped_);
    return glm::normalize(socketNow_ * glm::conjugate(socketAds_[k]) * weaponRotInHand_[k]);
}

// The gun's turn in the hand goes with the pose it belongs to (a clip without one: as aiming).
void Character::MixSocket(const Clip* clip, float time, float weight) {
    glm::quat q = socketAds_[static_cast<int>(equipped_)];
    if (clip) clip->SocketAt(time, q);
    socketNow_ = weight >= 1.0f ? q : NLerp(socketNow_, q, weight);
}

// How far the grip point of the left palm sits above the underside of what it holds up (the grip
// point is a finger's thickness beyond the skin, so a palm against the underside puts it inside).
constexpr float kPalmUnder = 0.012f;

// Where the support hand is on the weapon in the hold as it plays now.
void Character::ReadSupport(const Pose& hold) {
    const auto&        m = sk_->Map();
    std::vector<Xform> g;
    ComputeGlobals(*sk_, hold, g);
    const Xform     right = g[m.hand[kRight]] * gripInHand_[kRight];
    const Xform     weapon{right.pos, glm::normalize(g[m.hand[kRight]].rot * GunInHand())};
    const glm::quat inv = glm::conjugate(weapon.rot);
    supportNow_         = weapon.Inverse().Apply((g[m.hand[kLeft]] * gripInHand_[kLeft]).pos);
    supportRotNow_      = glm::normalize(inv * g[m.hand[kLeft]].rot);
    // The clips were made on another rifle, and their support hand comes at this one from the
    // side. Here it holds this handguard: from below, palm up against it, the fingers going round
    // to the far side and the thumb forward along the near one.
    if (equipped_ == WeaponKind::Rifle && WeaponProp(equipped_) >= 0) {
        const PropDef&    def   = host_->Props()[WeaponProp(equipped_)].def;
        const WeaponPart& guard = PropLibrary::Parts(EquippedModel())[2];
        // The palm's place in the weapon's frame (x+ is the weapon's left): under the handguard
        // where the model puts the support hand (its bone grip_l), else under the guard's middle.
        const glm::vec3 under = Weapons::Look(EquippedModel()).hasSupportBone ? def.weapon.foregrip
                                                                             : glm::vec3(0.0f, guard.centre.y - guard.half.y, guard.centre.z - 0.02f);
        supportNow_ = glm::vec3(under.x - 0.004f, under.y + kPalmUnder, under.z) - def.grip;
        const glm::vec3 fingers = glm::normalize(glm::vec3(-0.80f, 0.06f, 0.60f));  // wrist to knuckles
        const glm::vec3 up      = glm::normalize(glm::vec3(-0.25f, 1.0f, 0.0f));    // out of the palm
        const glm::vec3 thumb   = glm::normalize(glm::cross(up, fingers));
        const glm::quat palm    = glm::normalize(glm::quat_cast(glm::mat3(glm::cross(thumb, fingers), thumb, fingers)));
        supportRotNow_          = glm::normalize(palm * glm::conjugate(gripInHand_[kLeft].rot));
    }
}

// Not aiming: the ready hold; running, the run that carries it; crouched, the crouched hold.
void Character::SampleCarry(float speed, float dt, Pose& out) {
    const bool  rifle = equipped_ == WeaponKind::Rifle;
    const Clip* idle  = anims_->Get(rifle ? "rifle_lower" : "pistol_idle");
    const Clip* aimC  = anims_->Get(rifle ? "rifle_aim" : "pistol_aim");
    if (idle) idle->Sample(idle->loop ? upperTime_ : idle->duration, out, *sk_);
    else if (aimC) aimC->Sample(upperTime_, out, *sk_);
    MixSocket(idle ? idle : aimC, upperTime_, 1.0f);
    if (idle && idle->loop && state_ == BodyState::Locomotion) {
        // Walking keeps the ready hold (ApplySway moves it); the run's carry comes in from there,
        // no faster than arms can swing a weapon across (a sprint's start crosses the band at once).
        // (Firing from the hip it stays the ready hold, turned on the target: not carried.)
        const float goal = wantHip_ ? 0.0f : Saturate((speed - tuning.walkSpeed * 1.1f) / std::max(tuning.jogSpeed - tuning.walkSpeed * 1.1f, 0.1f));
        carryRun_        = std::clamp(goal, carryRun_ - 3.0f * dt, carryRun_ + 3.0f * dt);
        const float w    = SmoothStep01(carryRun_);
        if (w > 0.0f) {
            // The run that goes the way the legs go (two of them between directions).
            float share[4];
            DirectionShares(gaitVel_, share);
            Pose  running, one;
            float done = 0.0f;
            for (int d = 0; d < 4; ++d) {
                const std::string slot = std::string(rifle ? "rifle" : "pistol") + "_carry_run" + (d == 0 ? "" : std::string("_") + kSwayDir[d]);
                const Clip*       run  = anims_->Get(slot.c_str());
                if (!run) run = anims_->Get(rifle ? "rifle_carry_run" : "pistol_carry_run");
                if (!run || share[d] <= 1e-3f) continue;
                const float t = GaitTime(*run, phase_, stride_, upperTime_);
                done += share[d];
                run->Sample(t, one, *sk_);
                if (done == share[d]) running = one;
                else BlendPose(running, running, one, share[d] / done);
                MixSocket(run, t, w * share[d] / std::max(w * done + (1.0f - w), 1e-4f));
            }
            if (done > 0.0f) BlendPose(out, out, running, w);
        }
    }
    // Down in a crouch the weapon is held lower and closer, the back bent over it.
    if (crouchAlpha_ > 0.0f) {
        if (const Clip* low = anims_->Get(rifle ? "rifle_crouch_idle" : "pistol_crouch_idle")) {
            Pose lowPose;
            low->Sample(upperTime_, lowPose, *sk_);
            BlendPose(out, out, lowPose, crouchAlpha_);
            MixSocket(low, upperTime_, crouchAlpha_);
        }
    }
}

void Character::AimOffset(Pose& pose, float yaw, float pitch, bool hip) const {
    const AimGrid& grid = (hip ? hipGrid_ : aimGrid_)[static_cast<int>(equipped_)];
    const int      py = pitch >= 0.0f ? 2 : 0, yy = yaw >= 0.0f ? 2 : 0;
    const float    tp = Saturate(pitch / grid.pitch[py]), ty = Saturate(yaw / grid.yaw[yy]);
    for (int b : UpperBones()) {
        const size_t    i      = static_cast<size_t>(b);
        const glm::quat centre = NLerp(kQuatIdentity, grid.turn[py][1][i], tp);
        const glm::quat side   = NLerp(grid.turn[1][yy][i], grid.turn[py][yy][i], tp);
        pose.local[b].rot      = glm::normalize(pose.local[b].rot * NLerp(centre, side, ty));
    }
}

// The trunk, the shoulders and the arms move with the steps, as they do in an armed walk.
// `weight`: how much of it the moment lets through.
void Character::ApplySway(float weight, float dt) {
    const float speed  = glm::length(gaitVel_);
    const bool  moving = state_ == BodyState::Locomotion && speed > 0.15f;
    swayAlpha_         = std::clamp(swayAlpha_ + (moving ? 4.0f : -4.0f) * dt, 0.0f, 1.0f);
    if (equipped_ == WeaponKind::None || swayAlpha_ <= 0.0f || weight <= 0.0f || speed < 1e-3f) return;
    const int   k = static_cast<int>(equipped_);
    float     share[4];
    DirectionShares(gaitVel_, share);
    const std::vector<int> upper = UpperBones();
    std::vector<glm::quat> sum(static_cast<size_t>(sk_->Count()), glm::quat(0.0f, 0.0f, 0.0f, 0.0f));
    Pose                   tmp;
    float                  amount = 0.0f;
    for (int stance = 0; stance < 2; ++stance) {
        const float in   = stance ? crouchAlpha_ : 1.0f - crouchAlpha_;
        const float size = Saturate(speed / std::max(stance ? tuning.crouchSpeed : tuning.walkSpeed, 0.1f));
        for (int d = 0; d < 4; ++d) {
            const Clip& c = sway_[k][stance][d];
            const float w = in * share[d] * size;
            if (w <= 1e-3f || !c.Valid()) continue;
            c.Sample(GaitTime(c, phase_, stride_, upperTime_), tmp, *sk_);
            for (int b : upper) {
                const glm::quat r = tmp.local[b].rot;
                sum[static_cast<size_t>(b)] = sum[static_cast<size_t>(b)] + (r.w < 0.0f ? -r : r) * w;
            }
            amount += w;
        }
    }
    // The walks the guns came with are aiming walks, made to keep the weapon still. Walking
    // without aiming, the arms are loose: some of the armed run's own swing goes on top.
    const float carried = SmoothStep01(carryRun_);
    const float loose   = 0.3f * (1.0f - SmoothStep01(std::max(aimAlpha_, hipAlpha_))) * (1.0f - carried) * (1.0f - 0.5f * crouchAlpha_) * Saturate(speed / std::max(tuning.walkSpeed, 0.1f));
    std::vector<glm::quat> run(static_cast<size_t>(sk_->Count()), glm::quat(0.0f, 0.0f, 0.0f, 0.0f));
    float                  ran = 0.0f;
    for (int d = 0; d < 4 && loose > 1e-3f; ++d) {
        const Clip& c = sway_[k][2][d];
        if (share[d] <= 1e-3f || !c.Valid()) continue;
        c.Sample(GaitTime(c, phase_, stride_, upperTime_), tmp, *sk_);
        for (int b : upper) {
            const glm::quat r = tmp.local[b].rot;
            run[static_cast<size_t>(b)] = run[static_cast<size_t>(b)] + (r.w < 0.0f ? -r : r) * share[d];
        }
        ran += share[d];
    }
    if (amount <= 1e-3f && ran <= 1e-3f) return;
    // (Over the run that carries the gun, the walk's sway does not belong: the run has its own.)
    const float own  = 1.0f - carried * (1.0f - std::max(aimAlpha_, hipAlpha_));
    const float w    = std::min(amount, 1.0f) * weight * own * SmoothStep01(swayAlpha_);
    const float wRun = ran > 1e-3f ? loose * weight * SmoothStep01(swayAlpha_) : 0.0f;
    for (int b : upper) {
        if (item_[kLeft] >= 0 && maskArm_[kLeft][static_cast<size_t>(b)] > 0.0f) continue;  // that arm has its own business
        glm::quat move = amount > 1e-3f ? NLerp(kQuatIdentity, glm::normalize(sum[static_cast<size_t>(b)]), w) : kQuatIdentity;
        if (wRun > 0.0f) move = glm::normalize(move * NLerp(kQuatIdentity, glm::normalize(run[static_cast<size_t>(b)]), wRun));
        pose_.local[b].rot = glm::normalize(pose_.local[b].rot * move);
    }
    ComputeGlobals(*sk_, pose_, globals_);
}

}  // namespace loco
