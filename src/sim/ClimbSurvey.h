#pragma once
/**
 * ClimbSurvey - Which top edges of the level can be climbed, mantled or vaulted, found the way a
 * character finds them when it jumps at one (Character::ProbeEdge: the same rays, the same rules).
 *
 * Every solid box's upright sides are walked along their top edge every 0.5 m; at each point a
 * probe stands 0.9 m out on whatever floor is there, facing the face. Neighbouring points that
 * give the same move are joined into one segment. The level then marks each segment with a band
 * just under the edge (yellow: mantle, orange: climb, green: vault), so what can be climbed is
 * visible, and the tests check that every marked edge is climbed in play.
 */

#include <string>
#include <vector>

#include "core/Math.h"
#include "world/Level.h"

namespace loco {

class PhysicsWorld;

struct ClimbEdge {
    glm::vec3 a{0.0f}, b{0.0f};  // the segment along the top edge (world)
    glm::vec3 normal{0.0f};      // out of the face, level
    int       kind   = -1;       // TraverseKind
    float     height = 0.0f;     // top above the floor in front, m
    int       box    = -1;       // index in Level::boxes
    glm::vec3 stand{0.0f};       // where the probe stood for the point nearest the middle (feet)
};

// Every climbable segment of the level's solid, climbable boxes (`physics` holds their bodies).
std::vector<ClimbEdge> SurveyClimbEdges(const Level& level, PhysicsWorld& physics);
// The band that shows a segment (a decal box under its edge, on the face).
LevelBox ClimbEdgeMark(const ClimbEdge& e);
const char* ClimbKindName(int kind);

}  // namespace loco
