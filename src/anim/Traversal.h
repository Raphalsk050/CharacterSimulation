#pragma once
/**
 * Traversal - what a climbing or vaulting clip does to an obstacle, read off the motion itself.
 *
 * A mantle, a hurdle or a climb is authored against one obstacle (Epic's clips name its height:
 * "Mantle_1_0" is a 1.0 m ledge). To play it against a real obstacle of another height and at
 * another distance, the character needs to know, in the clip's own space (metres, +Z ahead,
 * the feet on the floor at y = 0 at the first frame):
 *   - where the obstacle's front face was (and its back face, for something jumped over),
 *   - when the last foot leaves the floor and when the first one comes down (on top, or on the
 *     floor behind),
 *   - when and where each hand rests on the top edge.
 * All of it is measured from the bones: the obstacle is the free gap no part of the body below
 * its top ever entered; a foot is down when its sole is at the floor (or at the top) and still;
 * a hand rests when the wrist is at the top's height and still.
 */
#include <algorithm>
#include <string>
#include <vector>

#include "anim/Clip.h"
#include "anim/Skeleton.h"

namespace loco {

enum class TraverseKind { Mantle, Hurdle, Climb };
const char* ToString(TraverseKind k);

struct TraverseHand {
    float     t0 = -1.0f, t1 = -1.0f;  // resting on the top between these times (t0 < 0: never)
    glm::vec3 wrist{0.0f};             // where, clip space
};

struct TraverseClip {
    TraverseKind kind   = TraverseKind::Mantle;
    float        height = 1.0f;   // the obstacle the clip was made against (top, m above the floor)
    float        face   = 0.0f;   // front face, z
    float        back   = -1.0f;  // back face, z (Hurdle; < 0 for a deep top)
    float        firstOff = 0.0f, lastOff = 0.0f;  // feet leaving the floor
    float        land  = 0.0f;    // first foot down: on top (Mantle, Climb) or on the floor behind (Hurdle)
    float        apex  = 0.0f;    // hips highest (Hurdle)
    float        rise  = 0.0f;    // the body has to be at the real top's height by now
    float        align = 0.0f;    // the first touch of the obstacle: hands or the take-off
    float        exit  = 0.0f;    // locomotion can take over from here
    float        startSpeed = 0.0f, exitSpeed = 0.0f;  // m/s of the root
    std::vector<float> toes;      // the furthest toe ahead, z, at every 1/60 s
    TraverseHand hand[2];
    bool         ok = false;
    std::string  problem;         // why not, when !ok

    // Distance from the root to the front face at clip time t (along the clip's start heading).
    float FaceDistance(const Clip& c, float t) const { return face - c.RootAt(t).pos.z; }
    float ToesAt(float t) const {
        if (toes.empty()) return 0.0f;
        const size_t i = static_cast<size_t>(std::clamp(t * 60.0f, 0.0f, static_cast<float>(toes.size() - 1)));
        return toes[i];
    }
};

TraverseClip AnalyzeTraverse(const Clip& clip, const Skeleton& sk, TraverseKind kind, float height);

}  // namespace loco
