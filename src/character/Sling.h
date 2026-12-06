#pragma once
/**
 * Sling - a long gun carried on its strap, as a soldier slings one on the back: muzzle down on
 * the right of the back, the stock at the shoulder blade, the pistol grip at the waist facing the
 * spine, the gun's side flat on the back. The strap runs from the stock up over the left
 * shoulder, down across the chest to the right hip and round the flank to the front swivel.
 *
 * Two pieces of physics, each kept from doing anything a gun on a strap does not:
 *   - The gun hangs from its rear swivel as a damped pendulum (Pendulum.h) in the trunk's frame.
 *     It swings as the body moves under it, the back stops it going in, the strap's pull brings it
 *     back to its lie, and how far it may swing out or to the side is limited. The right thigh and
 *     the hips, swinging back as the body walks, knock it out. The swivel itself rides a stiff
 *     short spring (the strap's give): it bounces a little at each step.
 *   - The strap is an engine rope (se::Rope) held at the gun's two swivels, always on the body: it
 *     lies on the trunk (capsules on the bones), leashed to its path over the shoulder while the
 *     gun is on the back; with the gun in the hands it is let off its leashes and slides over the
 *     body and the arms as the gun comes round, still over the shoulder, as a sling does.
 *
 * Everything is worked out in the trunk's frame and carried with it (a share of the body's own
 * movement is felt, as by a strap worn snug): a body that runs, turns or falls drags the gun
 * along without flinging it, and a body moved far in one tick (a teleport) takes the gun and the
 * strap with it as they were.
 */

#include <vector>

#include "anim/Skeleton.h"
#include "character/Pendulum.h"
#include "core/Math.h"
#include "engine/physics/Rope.h"

namespace loco {

class Sling {
   public:
    // Where the gun's strap swivels are, and its centre of mass, in the gun's frame.
    static glm::vec3 RearSwivel() { return {0.0f, -0.065f, -0.36f}; }
    static glm::vec3 FrontSwivel() { return {-0.024f, 0.0f, 0.26f}; }
    static glm::vec3 CentreOfMass() { return {0.0f, -0.02f, -0.06f}; }

    // Laid out for a body: the gun's lie and the strap's path from the bind pose. `shape`: the
    // gun's triangles (its frame): it lies on the skin as skinned, its lie fitted to the skin of
    // the body standing (`standing`: its bones, character space; the bind pose if none).
    void Setup(const Skeleton& sk, const std::vector<glm::vec3>& shape = {}, const std::vector<Xform>& standing = {});
    bool Ready() const { return ready_; }
    const Skeleton* For() const { return sk_; }

    // The gun at rest on the back, in character space at the bind pose (its frame: +Z the muzzle).
    const Xform& RestBind() const { return restBind_; }
    // The trunk frame: bind-pose character space carried by the chest bone.
    Xform Trunk(const Xform& world, const std::vector<Xform>& globals) const;

    // The swing, one tick: `hung` while the gun is on the back (in the hands, it is let be and
    // starts again from its lie); `hold` eases it to its lie (a hand is going for it).
    void Swing(float dt, const Xform& world, const std::vector<Xform>& globals, bool hung, bool hold);
    // Where the gun hangs now (the rest lie when it is not hung).
    Xform Hung(const Xform& world, const std::vector<Xform>& globals) const;

    // The strap, one tick, held at the gun as it is now (`gun`: its frame in the world). `worn`:
    // the gun is on the back (the strap is leashed to its path); otherwise it slides free over the body.
    // `onTheWay`: the gun going between the back and the hands. `floorY`: the ground under it (a
    // body down on the ground lies on the strap).
    void Strap(float dt, const Xform& world, const std::vector<Xform>& globals, const Xform& gun, bool worn, bool onTheWay = false, float floorY = -1e9f);
    void Hide() { strapOn_ = false; }

    const se::Rope& Rope() const { return rope_; }
    bool            StrapShown() const { return strapOn_ && rope_.Ready(); }
    float           Worn() const { return worn_; }
    // Worn: how far the strap is off its path on the body at the most (m), and at which point
    // (counted from the stock; -1: not worn).
    float           OffPath() const { return offPath_; }
    int             OffPathAt() const { return offPathAt_; }
    const std::vector<glm::vec3>& Places() const { return places_; }  // where each point is leashed (world), last tick
    // How long the strap is let out now, against its length worn snug (1: snug).
    float           LetOut() const { return wornLength_ > 0.0f ? length_ / wornLength_ : 1.0f; }
    // Worn: how long the strap is let out against the way it is leashed along (1: no slack).
    float           Slack() const { return route_ > 0.0f ? length_ / route_ : 1.0f; }
    // The trunk's capsules in the world (what the strap lies on), as last used.
    const std::vector<se::RopeCapsule>& Body() const { return body_; }

    // The swing now, in the trunk's frame: out from the back and to the side (radians, + = muzzle
    // out / to the left), how far the swivel has given (metres).
    float SwingOut() const { return swing_.Out(); }
    float SwingSide() const { return swing_.Side(); }
    float Give() const { return swing_.Give(); }
    // What a tick's swing hit: the back, a limit, the leg.
    int   Stops() const { return swing_.Stops(); }
    int   Resets() const { return swing_.Resets(); }
    const Pendulum& Swinging() const { return swing_; }

   private:
    // The body the strap lies on: the trunk, and the arms as big as `arms` (0..1) of their size.
    std::vector<se::RopeCapsule> Capsules(const Xform& world, const std::vector<Xform>& globals, float arms) const;

    const Skeleton* sk_    = nullptr;
    bool            ready_ = false;
    Xform           restBind_;
    std::vector<BoneCapsule> trunk_, arms_;  // what the strap lies on; arms (the gun in the hands)
    std::vector<glm::vec3>   path_;          // the strap worn, in the bind pose: rear swivel .. front swivel
    std::vector<int>         pathBone_;      // ... each point carried by the bone it lies on
    std::vector<glm::vec3>   pathLocal_;     // ... in that bone's frame
    int                      hipsBone_ = -1;
    std::vector<glm::vec3>   pathHips_;      // ... in the hips' frame
    std::vector<float>       pathHipsW_;     // ... how much the hips carry it (0 the chest, 1 the hips)
    std::vector<float>       pathAt_;        // ... how far along it each point is (m, bind pose)
    size_t                   rearLeave_ = 0, frontLeave_ = 0;  // where on it the strap comes onto the body and leaves it
    float           wornLength_ = 1.3f;
    int             shoulderBone_ = -1;
    glm::vec3       shoulderTop_{0.0f};  // the top of the left shoulder, where the strap goes over (that bone's frame)
    float           length_ = 1.3f;      // the strap as it is let out now (taken in with the gun in the hands)

    Pendulum swing_;  // the gun on the back (carried by the chest)

    // The strap.
    se::Rope                     rope_;
    bool                         strapOn_ = false;
    Xform                        strapTrunkWas_;
    float                        worn_ = 1.0f;
    float                        armsOn_ = 0.0f;  // how much the arms keep the strap off them (0..1)
    std::vector<se::RopeCapsule> body_;
    std::vector<glm::vec3>       places_;  // where each point of the strap is leashed to, last tick
    float                        route_ = 0.0f;  // the way it is leashed along, worn (m), last tick
    float                        offPath_   = 0.0f;
    int                          offPathAt_ = -1;
};

}  // namespace loco
