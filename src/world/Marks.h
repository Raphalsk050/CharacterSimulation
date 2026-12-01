#pragma once
/**
 * Marks - What is left on the scenery: a bullet's hole where it struck, a tyre's skid where it
 * slid, the level's own stains. Kept here as plain boxes (each flat, its z the way it faces); the
 * app sends the nearest to the renderer, which lays them over the surfaces (SceneRenderer::SetDecals).
 * Nothing here draws: the tests ask it what a shot or a slide left behind.
 */

#include <memory>
#include <vector>

#include "world/Level.h"

namespace loco {

class Car;

struct Mark {
    glm::vec3 pos{0.0f};
    glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f};  // the box's own axes to the world's: z the way the mark faces, y along it
    glm::vec3 half{0.05f};
    glm::vec4 color{0.0f, 0.0f, 0.0f, 1.0f};  // a: how much of the mark at most
    int       kind      = 0;                   // 0 a bullet's hole, 1 a stain, 2 a tyre's skid, 3 blood, 4 soot
    float     roughness = 0.9f;
};

// A flat box facing along `normal`, its y along `along` (laid on the surface).
glm::quat MarkTurn(const glm::vec3& normal, const glm::vec3& along);

class MarkLayer {
   public:
    static constexpr size_t kKept      = 512;    // the oldest gives way
    static constexpr float  kSlide     = 0.55f;  // a wheel sliding this much (WheelState::slide) leaves rubber
    static constexpr float  kSkidPiece = 0.3f;   // m of skid to a piece

    void Clear();
    // A hole where a shot struck the scenery.
    void AddBulletHole(const glm::vec3& point, const glm::vec3& normal);
    // Blood where it fell or was thrown: `radius` m across (a drop 0.03, a splash 0.15, the pool
    // under a body 0.4). On a wall it runs down.
    void AddBlood(const glm::vec3& point, const glm::vec3& normal, float radius);
    // The soot a blast leaves on the ground or a wall, `radius` m across.
    void AddScorch(const glm::vec3& point, const glm::vec3& normal, float radius);
    // Once a tick: a piece of skid behind each wheel that slides, every kSkidPiece it goes.
    void UpdateSkids(const std::vector<std::unique_ptr<Car>>& cars);
    // The marks nearest `eye` (no further than `reach`), the level's own stains among them.
    std::vector<Mark> Nearest(const Level& level, const glm::vec3& eye, size_t count, float reach = 60.0f) const;
    const std::vector<Mark>& Kept() const { return marks_; }

   private:
    void                   Add(const Mark& mark);
    std::vector<Mark>      marks_;
    size_t                 next_ = 0;
    std::vector<glm::vec4> skidFrom_;  // for each wheel of each car: where its skid's last piece ended (w: 1 while skidding)
};

}  // namespace loco
