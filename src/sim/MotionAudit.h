#pragma once
/**
 * MotionAudit - Watches characters while the simulation runs and writes down every moment the
 * motion is not believable: when, for how long, how bad, which bone, in which state and clip.
 *
 * The quality metrics give distributions ("pose accel p99"); this gives incidents ("t=3.42 s,
 * GetIn, sit_enter: shin_l is 0.21 m through hatchback:door_fl"). One incident is one fault on one
 * subject for as long as it lasts, so the report stays short however long the run is.
 *
 * What it looks for, on top of PoseAudit's joint and volume checks:
 *   - pops: a bone's angular velocity, the pelvis or the whole character jumping in one tick
 *   - feet: sliding, sinking, floating, legs that do not match the body's speed
 *   - limbs through level geometry (rays along the bones) and through a car's meshes, dents and
 *     open doors included (segment against triangle)
 *   - balance while standing still, hands off what they hold, hips off the seat
 *
 * Attach it with Simulation::audit; nothing is measured, and nothing costs, when it is null.
 */

#include <algorithm>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "anim/PoseAudit.h"

namespace loco {

class Simulation;
class Character;
class Car;

struct AuditIncident {
    std::string        scenario, what, context, detail;
    int                character = 0;
    FaultKind          kind      = FaultKind::Pop;
    int                subject   = -1;
    float              t0 = 0.0f, t1 = 0.0f, tPeak = 0.0f, peak = 0.0f;
    std::vector<Xform> pose;       // character space, at the peak
    glm::vec3          at{0.0f};   // where, character space
    float Duration() const { return t1 - t0; }
    float Score() const { return (peak / LimitOf(kind)) * (0.3f + std::min(Duration(), 3.0f)); }
};

class MotionAudit {
   public:
    MotionAudit();
    ~MotionAudit();

    bool               allCharacters = false;  // false: the player only
    std::vector<float> snapshotTimes;          // seconds into a scenario at which to keep the player's pose as text

    void Begin(Simulation& sim, const std::string& scenario);
    void Sample(Simulation& sim, float dt);  // called by Simulation::Step
    void End();

    const std::vector<AuditIncident>& Incidents() const { return incidents_; }
    float                             Seconds() const { return seconds_; }
    // `top` incidents listed, the first `ascii` of them drawn.
    void Print(int top, int ascii) const;

   private:
    struct Track;
    struct CarGrids;
    void SampleCharacter(Simulation& sim, Character& c, Track& tr, float dt);
    void Emit(Track& tr, const Character& c, FaultKind kind, int subject, float value, const glm::vec3& at, const std::string& what = {},
              const char* detail = nullptr);
    void LimbsAgainstWorld(Simulation& sim, Character& c, Track& tr);
    void LimbsAgainstCar(Car& car, Character& c, Track& tr);

    const Skeleton*            sk_ = nullptr;
    BodyModel                  body_;
    std::vector<int>           major_;
    std::vector<AuditIncident> incidents_;
    std::vector<std::string>   snapshots_;
    std::vector<std::unique_ptr<Track>> tracks_;
    std::unique_ptr<CarGrids>  grids_;
    std::string                scenario_;
    std::vector<std::pair<std::string, float>> scenarioSeconds_;
    float                      time_ = 0.0f, seconds_ = 0.0f;
    std::vector<PoseFault>     faults_;
};

}  // namespace loco
