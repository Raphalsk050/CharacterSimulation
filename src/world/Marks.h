#pragma once
/**
 * Marks - What is left on the scenery: a bullet's hole where it struck, a tyre's skid where it
 * slid, the level's own stains. Kept here as plain boxes (each flat, its z the way it faces); the
 * app sends the ones in view to the renderer, which lays them over the surfaces (SceneRenderer::SetDecals).
 * Nothing here draws: the tests ask it what a shot or a slide left behind.
 */

#include <cstdint>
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
    uint32_t  serial    = 0;                   // the order it was made in (older: smaller)
};

// A flat box facing along `normal`, its y along `along` (laid on the surface).
glm::quat MarkTurn(const glm::vec3& normal, const glm::vec3& along);

// What the eye sees: where it is and its view-projection matrix (the frustum marks are tested against).
struct MarkView {
    glm::vec3 eye{0.0f};
    glm::mat4 viewProj{1.0f};
    bool      frustum = false;  // false: no frustum known (every mark within reach counts as seen)
    float     margin  = 0.0f;   // the frustum widened by this much a metre of distance (a matrix a frame old)
    bool      Sees(const glm::vec3& centre, float radius) const;
};

class MarkLayer {
   public:
    static constexpr size_t kKept      = 2048;   // past this, the oldest one out of sight gives way
    static constexpr float  kSlide     = 0.55f;  // a wheel sliding this much (WheelState::slide) leaves rubber
    static constexpr float  kSkidPiece = 0.3f;   // m of skid to a piece
    static constexpr float  kFadeOut   = 0.8f;   // s a mark in sight takes to go when it has to give way

    void Clear();
    // A hole where a shot struck the scenery. `depth`: how far its box reaches either side of the
    // surface (a hole in a board 2 cm thick must not show on the far face where nothing went
    // through); `size`: half its width (an exit is torn wider than the way in).
    void AddBulletHole(const glm::vec3& point, const glm::vec3& normal, float depth = 0.03f, float size = 0.045f);
    // Blood where it fell or was thrown: `radius` m across (a drop 0.03, a splash 0.15, the pool
    // under a body 0.4). On a wall it runs down.
    void AddBlood(const glm::vec3& point, const glm::vec3& normal, float radius);
    // The soot a blast leaves on the ground or a wall, `radius` m across.
    void AddScorch(const glm::vec3& point, const glm::vec3& normal, float radius);
    // Once a tick: a piece of skid behind each wheel that slides, every kSkidPiece it goes.
    void UpdateSkids(const std::vector<std::unique_ptr<Car>>& cars);
    // Every mark whose middle is inside this box (the part of a pane or a board that broke away:
    // its holes go with it).
    int  EraseInside(const glm::vec3& centre, const glm::quat& rot, const glm::vec3& half);
    // Where the eye is now, and the time (s): which marks are in sight decides which give way when
    // there are too many, and the ones fading out go on fading.
    void SetView(const MarkView& view, double time);
    // The marks to draw (no more than `count`): those in sight (all within `reach` when the view
    // has no frustum), the nearest first, a large one counting as nearer than a speck at the same
    // distance; the level's own stains among them. Only the last few before the cut are faded, so
    // that one giving its place to another does it unseen.
    std::vector<Mark> Shown(const Level& level, const MarkView& view, size_t count, float reach = 60.0f) const;
    // The same with no frustum: the nearest to `eye`.
    std::vector<Mark> Nearest(const Level& level, const glm::vec3& eye, size_t count, float reach = 60.0f) const;
    const std::vector<Mark>& Kept() const { return marks_; }
    size_t                   Fading() const { return dying_.size(); }
    uint32_t                 Made() const { return serial_; }  // marks made since the last Clear

   private:
    void Add(const Mark& mark);
    struct Dying {
        Mark   mark;
        double since = 0.0;
    };
    std::vector<Mark>      marks_;
    std::vector<Dying>     dying_;  // given way while in sight: fading out over kFadeOut
    uint32_t               serial_ = 0;
    MarkView               view_;
    double                 time_ = 0.0;
    std::vector<glm::vec4> skidFrom_;  // for each wheel of each car: where its skid's last piece ended (w: 1 while skidding)
};

}  // namespace loco
