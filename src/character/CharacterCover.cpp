// Taking cover.
//
// The cover key (or an AI's coverHold) puts the body's back to the wall or low obstacle in reach:
// it walks the last of the way there, turns round and settles, crouched behind something under
// kCoverLowBelow, standing behind anything taller. The stick then moves it along the face, looking
// the way it goes; at the end of the face it stops and plays the corner idle. Aiming rises over a
// low cover (or holds the weapon up over it, blind), or steps out past the end of a high one, with
// the body's own aim; let go, it goes back to where it was. The key again, or the stick held away
// from the wall, leaves; so does the face going (moved, gone) and anything that takes the body
// off its feet.
//
// The clips (assets/animsets/cover.json, scripts/animset_cover.py) stand with the back to the wall
// at the root's +X, looking along -Z (l) or +Z (r); the walks go along their root's +Z with the
// wall beside them. In cover the body's yaw is the wall's normal and each clip is turned onto it at
// the root's children, so a change of clips is a change of pose the inertializer eases, never a
// turn of the root. The 1h clips move the arms alone: they are laid over the empty-handed ones.
#include <algorithm>
#include <cmath>
#include <string>

#include "character/Character.h"
#include "core/Math.h"

namespace loco {

const char* ToString(CoverPhase p) {
    switch (p) {
        case CoverPhase::None: return "none";
        case CoverPhase::Enter: return "enter";
        case CoverPhase::Hold: return "hold";
        case CoverPhase::Move: return "move";
        case CoverPhase::Peek: return "peek";
    }
    return "?";
}

namespace {

constexpr int   kSolid     = Layer::Static | Layer::Vehicle | Layer::Prop;
constexpr float kProbeH    = 0.55f;  // m over the feet the face is looked for at
constexpr float kHalfWidth = 0.22f;  // m the face must go on either side of where it was met
constexpr float kOut       = 0.30f;  // m out from the face the checks along and up it start from
constexpr float kKeepOff   = 0.035f; // m between the capsule and the face
constexpr float kBackGap   = 0.03f;  // m between the back (as posed) and the face

// The pose turned by q and moved by shift (character space) at the root's children. (Some clips
// keep an up-axis turn in the root, -90 deg about X: the turn and the shift are taken into its frame.)
void TurnRootChildren(const Skeleton& sk, Pose& pose, const glm::quat& q, const glm::vec3& shift) {
    const int       root = sk.Root();
    const glm::quat r    = pose.local[static_cast<size_t>(root)].rot;
    const glm::quat ql   = glm::normalize(glm::conjugate(r) * q * r);
    const glm::vec3 sl   = glm::conjugate(r) * shift;
    for (int b = 0; b < sk.Count(); ++b) {
        if (sk[b].parent != root) continue;
        Xform& x = pose.local[static_cast<size_t>(b)];
        x.rot    = glm::normalize(ql * x.rot);
        x.pos    = ql * x.pos + sl;
    }
}

// A face turned as `n` met from `base` (a point out in front of it) at the level `h` over base,
// within `reach` towards -n.
bool FaceAt(const PhysicsWorld& pw, const glm::vec3& base, const glm::vec3& n, float h, float reach) {
    const glm::vec3 from = base + kUp * h;
    RayHit          hit;
    if (!pw.Raycast(from, from - n * reach, hit, kSolid)) return false;
    const glm::vec3 fn = Flatten(hit.normal);
    return glm::length(fn) > 0.9f && glm::dot(fn / glm::length(fn), n) > 0.7f;
}

// How tall the face is over base.y (m): the highest level a level ray still meets it at, then a
// ray down onto its top just behind the face.
float FaceHeight(const PhysicsWorld& pw, const glm::vec3& base, const glm::vec3& n) {
    static const float kLevels[] = {0.8f, 1.0f, 1.2f, 1.4f, 1.6f, 1.8f, 2.1f, 2.4f, Character::kCoverTall};
    float              lo = kProbeH, hi = -1.0f;
    for (float h : kLevels) {
        if (!FaceAt(pw, base, n, h, 2.0f * kOut)) {
            hi = h;
            break;
        }
        lo = h;
    }
    if (hi < 0.0f) return Character::kCoverTall;
    const glm::vec3 behind = base - n * (kOut + 0.06f);
    RayHit          hit;
    if (pw.Raycast(behind + kUp * (hi + 0.02f), behind + kUp * (lo - 0.02f), hit, kSolid) && hit.normal.y > 0.5f) return hit.point.y - base.y;
    return 0.5f * (lo + hi);
}

CoverWall Probe(const PhysicsWorld& pw, const glm::vec3& feet, const glm::vec3& dirIn, float reach, bool wide) {
    CoverWall       w;
    const glm::vec3 dir  = SafeNormalize(Flatten(dirIn), kFwd);
    const glm::vec3 from = feet + kUp * kProbeH;
    RayHit          hit;
    if (!pw.Raycast(from, from + dir * reach, hit, kSolid)) {
        w.why = "nothing in reach";
        return w;
    }
    glm::vec3 n = Flatten(hit.normal);
    if (glm::length(n) < 0.9f) {
        w.why = "not upright";
        return w;
    }
    n = glm::normalize(n);
    if (glm::dot(n, -dir) < 0.5f) {
        w.why = "met edge on";
        return w;
    }
    w.normal = n;
    w.point  = hit.point;
    w.body   = hit.body;
    w.dist   = glm::dot(Flatten(feet - hit.point), n);
    const glm::vec3 base = glm::vec3(hit.point.x, feet.y, hit.point.z) + n * kOut;
    // As wide as a body where it was met (a post, a pipe, a corner met at its tip hide nobody).
    if (wide) {
        const glm::vec3 t = glm::cross(kUp, n);
        for (float s : {-1.0f, 1.0f}) {
            if (!FaceAt(pw, base + t * (s * kHalfWidth), n, kProbeH, 2.0f * kOut)) {
                w.why = "too narrow";
                return w;
            }
        }
    }
    w.height = FaceHeight(pw, base, n);
    if (w.height < Character::kCoverLeast - 0.03f) {  // (a wall as tall as it, met at its top)
        w.why = "too short";
        return w;
    }
    w.found = true;
    return w;
}

}  // namespace

CoverWall Character::ProbeCover(const PhysicsWorld& pw, const glm::vec3& feet, const glm::vec3& dir, float reach) { return Probe(pw, feet, dir, reach, true); }

bool Character::CoverWallAt(const glm::vec3& feet, CoverWall& out) const {
    out = Probe(host_->Physics(), feet, -cover_.normal, std::max(mover_.Config().radius + 0.45f, 0.9f), false);
    return out.found && glm::dot(out.normal, cover_.normal) > 0.7f;
}

const char* Character::CoverHold() const { return equipped_ == WeaponKind::Rifle ? "2h" : equipped_ == WeaponKind::Pistol ? "1h" : "u"; }

void Character::CoverFace(float yaw) {
    // Seen from outside nothing moves: the last two poses are turned back by what the root turns.
    const glm::quat q = YawQuat(yaw_ - yaw);
    for (Pose* p : {&prevPose_, &prevPrevPose_}) {
        if (static_cast<int>(p->local.size()) == sk_->Count()) TurnRootChildren(*sk_, *p, q, glm::vec3(0.0f));
    }
    yaw_ = simYaw_ = yaw;
    yawVel_        = 0.0f;
}

void Character::BuildCoverClips() {
    // The pace of the walking clips (m/s), high and low: they are played at the pace the body goes.
    // (Every walk's legs are the empty-handed one's: the weapon walks move the arms alone.)
    for (int h = 0; h < 2; ++h) {
        float pace = 0.0f;
        int   n    = 0;
        for (const char* s : {"l", "r"}) {
            if (const Clip* w = anims_->Get(std::string("cover_u_") + (h ? "low" : "high") + "_walk_" + s); w && w->duration > 0.0f) {
                pace += glm::length(Flatten(w->RootDelta(0.0f, w->duration).pos)) / w->duration, ++n;
            }
        }
        coverPace_[h] = n ? pace / static_cast<float>(n) : 0.0f;
    }
}

bool Character::TakeCover(const glm::vec3& dirIn, const glm::vec3& face) {
    auto refuse = [&](const char* why) {
        cover_.why = why;
        ++cover_.refused;
        return false;
    };
    if (!tuning.cover) return refuse("cover is off");
    if (cover_.on) return refuse("in cover already");
    if (state_ != BodyState::Locomotion || !mover_.Grounded()) return refuse("not on its feet");
    if (carPhase_ != CarPhase::None || twoHand_ >= 0 || Reaching() || travMove_ >= 0) return refuse("hands or body busy");
    const PhysicsWorld& pw   = host_->Physics();
    const glm::vec3     feet = mover_.Feet();
    const glm::vec3     dir  = SafeNormalize(Flatten(dirIn), Forward());
    // The way asked first, as far as coverReach; then all round, nearer, the nearest face.
    CoverWall   best = ProbeCover(pw, feet, dir, tuning.coverReach);
    const char* why  = best.why;
    if (!best.found) {
        const float reach = std::min(tuning.coverReach, 1.1f);
        for (int i = 1; i < 8; ++i) {
            const float     a = (i % 2 ? 1.0f : -1.0f) * static_cast<float>((i + 1) / 2) * (kPi / 4.0f);
            const CoverWall w = ProbeCover(pw, feet, YawQuat(a) * dir, reach);
            if (w.found && (!best.found || w.dist < best.dist)) best = w;
        }
    }
    if (!best.found) return refuse(why);
    const glm::vec3 n = best.normal;
    cover_.on        = true;
    cover_.phase     = CoverPhase::Enter;
    cover_.phaseTime = 0.0f;
    cover_.normal    = n;
    cover_.height    = best.height;
    cover_.low       = best.height < kCoverLowBelow;
    cover_.wall      = glm::vec3(best.point.x, feet.y, best.point.z);
    cover_.edge[0] = cover_.edge[1] = -1.0f;
    cover_.corner = cover_.blind = false;
    cover_.why.clear();
    const glm::vec3 t    = glm::cross(kUp, n);  // right, as seen facing the wall
    const glm::vec3 look = glm::length(Flatten(face)) > 0.1f ? Flatten(face) : dir;
    if (std::abs(glm::dot(look, t)) > 0.05f) cover_.side = glm::dot(look, t) > 0.0f ? 1 : 0;
    // Where it stands: its axis as far off the face as the capsule keeps, where the probe met it.
    coverSpot_ = cover_.wall + n * (mover_.Config().radius + kKeepOff);
    coverVel_ = coverAcc_ = glm::vec3(0.0f);
    coverAway_            = 0.0f;
    coverFromYaw_         = yaw_;
    coverPlaying_.clear();
    ++cover_.taken;
    return true;
}

void Character::LeaveCover(const char* why) {
    if (!cover_.on) return;
    const bool posed = coverPose_ > 0.0f;
    cover_.on        = false;
    cover_.phase     = CoverPhase::None;
    cover_.corner = cover_.blind = false;
    cover_.why                   = why;
    ++cover_.left;
    coverPose_ = coverUpper_ = 0.0f;
    coverPlaying_.clear();
    simYaw_ = yaw_;
    if (posed) TransitionNow(0.22f);
}

void Character::CoverEdges() {
    const PhysicsWorld& pw   = host_->Physics();
    const glm::vec3     feet = mover_.Feet();
    const glm::vec3     n    = cover_.normal;
    const glm::vec3     t    = glm::cross(kUp, n);
    const glm::vec3     base = feet + n * (kOut - glm::dot(Flatten(feet - cover_.wall), n));
    // (Still as tall as the cover is taken for: a low wall going on from a high one is the high
    // one's end.)
    const float need = cover_.low ? kCoverLeast - 0.05f : kCoverLowBelow + 0.05f;
    auto        face = [&](float along) {
        const glm::vec3 at = base + t * along;
        return FaceAt(pw, at, n, kProbeH, 2.0f * kOut) && FaceAt(pw, at, n, need, 2.0f * kOut);
    };
    for (int s = 0; s < 2; ++s) {
        const float sign = s == 1 ? 1.0f : -1.0f;
        cover_.edge[s]   = -1.0f;
        for (float d = 0.15f; d <= 1.2f + 1e-3f; d += 0.15f) {
            if (face(sign * d)) continue;
            float lo = d - 0.15f, hi = d;  // there at lo, not at hi
            for (int i = 0; i < 3; ++i) {
                const float mid = 0.5f * (lo + hi);
                (face(sign * mid) ? lo : hi) = mid;
            }
            cover_.edge[s] = 0.5f * (lo + hi);
            break;
        }
    }
}

void Character::UpdateCoverIntent(const CharacterInput& in, float dt) {
    const glm::vec3 move = Flatten(in.move);
    const float     mag  = std::min(glm::length(move), 1.0f);
    if (!cover_.on) {
        coverRetry_ -= dt;
        const bool asked = (in.cover && in.coverHold != 0) || (in.coverHold == 1 && coverRetry_ <= 0.0f);
        if (!asked || !(state_ == BodyState::Locomotion || state_ == BodyState::Land)) return;
        // Where to look: as told, else the stick, else the view.
        glm::vec3 dir = Flatten(in.coverDir);
        if (glm::length(dir) < 0.1f) dir = mag > 0.3f ? move : Flatten(in.aimDir);
        glm::vec3 face = Flatten(in.coverFace);
        if (glm::length(face) < 0.1f) face = mag > 0.3f ? move : Flatten(in.aimDir);
        if (!TakeCover(dir, face)) coverRetry_ = 0.5f;
        return;
    }
    cover_.phaseTime += dt;
    if (state_ != BodyState::Locomotion) return LeaveCover("off its feet");
    if (in.cover && in.coverHold != 1) return LeaveCover("let go");
    if (in.coverHold == 0) return LeaveCover("told to");
    if (twoHand_ >= 0 || carPhase_ != CarPhase::None || Reaching()) return LeaveCover("hands busy");
    const glm::vec3 n = cover_.normal, t = glm::cross(kUp, n);
    const glm::vec3 feet = mover_.Feet();
    // Held away from the wall a moment: off it, walking.
    coverAway_ = mag > 0.5f && glm::dot(move, n) > 0.6f * mag ? coverAway_ + dt : 0.0f;
    if (coverAway_ > 0.2f && cover_.phase != CoverPhase::Peek) return LeaveCover("walked away");
    // Jumped behind something low: up and round to face it, then over it (Character::UpdateIntent:
    // a vault where there is one). (Turned at once, the body flipped half a turn in a tick.)
    if (in.jump && cover_.low && cover_.phase != CoverPhase::Enter) {
        LeaveCover("jumped");
        coverVault_    = 1.2f;
        coverVaultYaw_ = YawOf(-n);
        return;
    }
    // Which way it looks: the way the stick pushes along the wall, else as told.
    const float along = glm::dot(move, t);
    if (cover_.phase != CoverPhase::Peek) {
        if (std::abs(along) > 0.3f) cover_.side = along > 0.0f ? 1 : 0;
        else if (std::abs(glm::dot(Flatten(in.coverFace), t)) > 0.1f) cover_.side = glm::dot(in.coverFace, t) > 0.0f ? 1 : 0;
    }

    // There: turned round onto the face.
    if (cover_.phase == CoverPhase::Enter) {
        const float len = glm::length(Flatten(coverSpot_ - feet));
        const float off = std::abs(AngleDiff(YawOf(n), yaw_));
        if ((len < 0.1f && off < Radians(30.0f)) || cover_.phaseTime > 2.5f) {
            if (len > 0.45f) return LeaveCover("could not get there");
            cover_.phase     = CoverPhase::Hold;
            cover_.phaseTime = 0.0f;
            coverVel_        = Flatten(mover_.Velocity());
            coverAcc_        = glm::vec3(0.0f);
            if (off > Radians(30.0f)) CoverFace(YawOf(n));
        }
        return;
    }

    // Aiming: up over low cover (or the weapon alone, blind), out past a high one's end.
    const bool armed = equipped_ != WeaponKind::None && drawT_ < 0.0f;
    const bool aim   = armed && (in.aim || in.fire);
    if (cover_.phase == CoverPhase::Hold || cover_.phase == CoverPhase::Move) {
        if (!aim || reloadTime_ >= 0.0f) return;
        // Aimed toward the closed side of high cover with the other end in reach: out past that end.
        auto open = [&](int s) { return cover_.edge[s] >= 0.0f && cover_.edge[s] <= 0.65f; };
        if (!cover_.low && !open(cover_.side) && open(1 - cover_.side)) cover_.side = 1 - cover_.side;
        const float end = cover_.edge[cover_.side];
        if (!cover_.low && (end < 0.0f || end > 0.65f)) {
            // Nothing to look round here: aimed, it steps off the wall to aim as anywhere.
            LeaveCover("aimed away from an end");
            return;
        }
        cover_.phase     = CoverPhase::Peek;
        cover_.phaseTime = 0.0f;
        cover_.blind     = cover_.low && in.blindFire;
        coverSpot_       = feet;
        coverPeek_       = cover_.low ? feet : feet + t * ((cover_.side == 1 ? 1.0f : -1.0f) * (end + tuning.coverStepOut)) + n * 0.1f;
        cover_.corner    = false;
        return;
    }
    if (cover_.phase == CoverPhase::Peek) {
        cover_.blind = cover_.low && in.blindFire;
        if (!aim) {
            // Back to where it was, round onto the face again.
            cover_.phase     = CoverPhase::Enter;
            cover_.phaseTime = 0.0f;
            cover_.blind     = false;
        }
    }
}

void Character::UpdateCoverMotion(const CharacterInput& in, float dt) {
    const glm::vec3 feet = mover_.Feet();
    const glm::vec3 move = Flatten(in.move);
    if (!mover_.Grounded() && mover_.AirTime() > 0.14f) return LeaveCover("off its feet");
    // The face behind: where it is (and how it turns), how tall. Gone (moved, or never went this
    // far): no holding to it.
    CoverWall w;
    if (!CoverWallAt(feet, w)) {
        LeaveCover("cover lost");
        ++cover_.lost;
        return;
    }
    cover_.normal = SafeNormalize(glm::mix(cover_.normal, w.normal, Damp(10.0f, dt)), cover_.normal);
    cover_.wall   = glm::vec3(w.point.x, feet.y, w.point.z);
    cover_.height = w.height;
    cover_.low    = w.height < kCoverLowBelow;
    const glm::vec3 n = cover_.normal, t = glm::cross(kUp, n);
    // Where it ends each way: every tick while it moves, now and then standing.
    if (cover_.phase == CoverPhase::Move || cover_.edge[0] < -0.5f || ++coverTick_ % 6 == 0) CoverEdges();
    // Along the wall at the cover's pace, the stick's share of it; stopped short of the end.
    float       v = 0.0f;
    const float a = glm::dot(move, t);
    if (std::abs(a) > 0.2f) v = tuning.coverSpeed * std::min((std::abs(a) - 0.2f) / 0.6f, 1.0f) * (a > 0.0f ? 1.0f : -1.0f);
    const float end = cover_.edge[v > 0.0f ? 1 : 0];
    // (The body's middle stops a shoulder's width short of the end.)
    if (v != 0.0f && end >= 0.0f) v *= Saturate((end - 0.3f) / 0.25f);
    // Held at its distance off the face.
    const float off  = glm::dot(Flatten(feet - cover_.wall), n);
    const float keep = std::clamp((mover_.Config().radius + kKeepOff - off) * 8.0f, -1.5f, 1.5f);
    SpringDamper(coverVel_, coverAcc_, t * v + n * keep, 0.07f, dt);
    mover_.Move(coverVel_, dt);
    simVel_ = coverVel_;
    simAcc_ = coverAcc_;
    const float speed = glm::dot(coverVel_, t);
    cover_.phase      = std::abs(speed) > 0.15f ? CoverPhase::Move : CoverPhase::Hold;
    if (std::abs(speed) > 0.15f) cover_.side = speed > 0.0f ? 1 : 0;
    cover_.corner = cover_.phase == CoverPhase::Hold && cover_.edge[cover_.side] >= 0.0f && cover_.edge[cover_.side] < 0.45f;
    // The body faces out of the wall (the clips turn it from there).
    yaw_    = WrapAngle(yaw_ + AngleDiff(YawOf(n), yaw_) * Damp(12.0f, dt));
    simYaw_ = yaw_;
    yawVel_ = 0.0f;
}

// How far the pose (character space) reaches behind the body's axis, towards the wall: the trunk
// and head as posed, a trunk's half depth behind them, the limbs as the body's parts are thick.
float Character::CoverBack(const Pose& pose) const {
    std::vector<Xform> g;
    ComputeGlobals(*sk_, pose, g);
    const auto& m    = sk_->Map();
    auto        at   = [&](int b) { return b >= 0 ? -g[static_cast<size_t>(b)].pos.z : -1.0f; };
    float       back = at(m.hips);
    for (int b : m.spineChain) back = std::max(back, at(b));
    back = std::max(back, at(m.head)) + 0.11f;  // (the trunk's half depth behind its middle)
    // ... and the shoulders, hips' sides and legs, which go to the wall side on in a walk, the
    // toes behind a kneel, the arms swinging.
    for (int s = 0; s < 2; ++s) {
        for (int b : {m.clavicle[s], m.upperArm[s], m.calf[s], m.foot[s]}) back = std::max(back, at(b) + 0.07f);
        for (int b : {m.toe[s], m.lowerArm[s], m.hand[s]}) back = std::max(back, at(b) + 0.05f);
        back = std::max(back, at(m.thigh[s]) + 0.08f);
        // The foot as the body's foot box (Ragdoll::Build): the heel 0.06 m behind the ankle, the
        // toe tips 0.075 m past the toe joint, the sole an ankle's height under it. (Kneeling on
        // the toes, the soles face the wall: they went 7 cm into it.)
        if (m.foot[s] < 0 || m.toe[s] < 0 || m.calf[s] < 0) continue;
        const glm::vec3 a    = g[static_cast<size_t>(m.foot[s])].pos;
        const glm::vec3 toe  = g[static_cast<size_t>(m.toe[s])].pos;
        const glm::vec3 knee = g[static_cast<size_t>(m.calf[s])].pos;
        const glm::vec3 d    = SafeNormalize(toe - a, kFwd);
        const glm::vec3 u    = SafeNormalize((knee - a) - d * glm::dot(knee - a, d), kUp);
        const glm::vec3 w    = glm::cross(d, u);
        for (float along : {-0.06f, glm::dot(toe - a, d) + 0.075f}) {
            for (float down : {0.0f, 0.1f}) {
                for (float side : {-0.05f, 0.05f}) back = std::max(back, -(a + d * along - u * down + w * side).z + 0.01f);
            }
        }
    }
    return back;
}

// The pose as shown (after the inertializer) kept off the face: a change of clip eases one pose
// into the next, and a limb went through the wall on the way (a kneel's foot, 7 cm, while the
// crouch turned into it). Only ever out, by what is in.
void Character::CoverClear(Pose& pose) const {
    if (coverPose_ <= 0.0f || !cover_.on) return;
    const float room = mover_.Config().radius + kKeepOff - CoverBack(pose) - 0.01f;
    if (room < 0.0f) TurnRootChildren(*sk_, pose, kQuatIdentity, glm::vec3(0.0f, 0.0f, -room));
}

bool Character::EvaluateCover(float dt, Pose& out) {
    const bool want = cover_.on && state_ == BodyState::Locomotion && (cover_.phase == CoverPhase::Hold || cover_.phase == CoverPhase::Move);
    if (!want) {
        if (coverPose_ > 0.0f) {
            coverPose_ = coverUpper_ = 0.0f;
            coverPlaying_.clear();
            TransitionNow(cover_.low ? 0.28f : 0.2f);  // (up out of the kneel as a person rises)
        }
        return false;
    }
    const std::string hold = CoverHold();
    const char*       h    = cover_.low ? "low" : "high";
    const char*       s    = cover_.side == 1 ? "r" : "l";
    const float       speed = glm::dot(coverVel_, glm::cross(kUp, cover_.normal));
    const bool        walk  = cover_.phase == CoverPhase::Move;
    const char*       what  = walk ? "walk" : cover_.corner ? "corner" : "idle";
    // The body: the 2h idles and corners are whole; every other weapon clip (the 2h walks, all the
    // 1h ones) moves the arms alone, laid over the empty-handed body.
    const bool        whole = hold == "2h" && !walk;
    const std::string slot  = std::string("cover_") + (whole ? "2h" : "u") + "_" + h + "_" + what + "_" + s;
    const Clip*       clip  = anims_->Get(slot);
    if (!clip) return false;  // (a set without the cover clips: the body stands as it would)
    const std::string arms  = hold != "u" && !whole ? std::string("cover_") + hold + "_" + h + "_" + what + "_" + s : std::string();
    const std::string key   = slot + arms;
    const bool        first = coverPose_ <= 0.0f;
    if (key != coverPlaying_) {
        // Low, the idle kneels and the walk goes crouched (the hips 0.35 m and 0.79 m up): a rise
        // and a sinking as long as a person's. A walk the other way turns the body round.
        const bool wasWalk = coverPlaying_.find("_walk_") != std::string::npos;
        const bool turned  = wasWalk && walk && coverPlaying_.find(std::string("_walk_") + s) == std::string::npos;
        TransitionNow(first ? (cover_.low ? 0.28f : 0.2f) : (cover_.low && wasWalk != walk) || turned ? 0.24f : 0.16f);
        // (Into a walk from where the feet are in its first step; idles from their start.)
        if (walk != wasWalk || first) coverClipT_ = 0.0f;
        coverPlaying_  = key;
        cover_.clipFor = 0.0f;
    }
    cover_.clipFor += dt;
    coverPose_ = 1.0f;
    // The arms go to the weapon's own hold while it is drawn, put away or reloaded.
    const float upper = drawT_ >= 0.0f || reloadTime_ >= 0.0f ? 0.0f : 1.0f;
    coverUpper_ += (upper - coverUpper_) * (first ? 1.0f : Damp(10.0f, dt));
    const float pace = coverPace_[cover_.low ? 1 : 0];
    const float rate = walk && pace > 0.1f ? std::clamp(std::abs(speed) / pace, 0.4f, 1.5f) : 1.0f;
    coverClipT_ += dt * rate;
    clip->Sample(coverClipT_, out, *sk_);
    if (!arms.empty()) {
        if (const Clip* a = anims_->Get(arms)) {
            a->Sample(coverClipT_, scratch2_, *sk_);
            BlendMasked(out, scratch2_, MaskCombine(maskArm_[kLeft], maskArm_[kRight]), 1.0f);
        }
    }
    // Onto the cover's frame: the idles' root looks along the wall to the body's left, the walks'
    // along the way they go (the body faces +Z in its own frame: the wall is behind).
    const float turn = walk && cover_.side == 0 ? -0.5f * kPi : 0.5f * kPi;
    TurnRootChildren(*sk_, out, glm::angleAxis(turn, kUp), glm::vec3(0.0f));
    // Back against the face: the trunk and head as posed, a trunk's half depth behind them, kept
    // kBackGap off it (the capsule keeps the axis off it by its radius).
    const float axis = mover_.Config().radius + kKeepOff;
    {
        const float back  = CoverBack(out);
        const float shift = axis - back - kBackGap;
        // Out from the face at once as a limb goes to it, back to it slowly (a pose eased in after
        // it lagged a swinging arm or a kneel's toes into the wall).
        coverShift_ = first ? shift : coverShift_ + (shift - coverShift_) * Damp(shift < coverShift_ ? 40.0f : 12.0f, dt);
        cover_.gap  = axis - back - coverShift_;
    }
    TurnRootChildren(*sk_, out, kQuatIdentity, glm::vec3(0.0f, 0.0f, -coverShift_));
    cover_.clip     = clip->name;
    debug_.clipName = slot + (arms.empty() ? "" : " + " + hold + " arms");
    for (int i = 0; i < 2; ++i) contact_[i] = walk ? (clip->ContactAt(static_cast<Side>(i), coverClipT_) ? 1.0f : 0.0f) : 1.0f;
    gaitVel_ = glm::vec2(0.0f, std::abs(speed));
    warp_    = 0.0f;
    return true;
}

}  // namespace loco
