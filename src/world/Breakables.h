#pragma once
// Breakables - Panes of glass, boards and panels (Level::panels) that break where they are struck.
// The pieces are made there and then from the point struck, not taken from a model broken
// beforehand: cells round the point (glass: rings and rays out from the hole; wood: long splinters
// along its grain; a panel: something between), each a slab of the panel's thickness with a
// convex outline. What breaks away, and what no longer holds to the frame through the others,
// becomes a loose body that falls and settles; the rest stays where it is, cracked. A piece still
// in place breaks again where it is struck next.

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "core/Math.h"
#include "world/Level.h"

namespace loco {

class PhysicsWorld;

class Breakables {
   public:
    static constexpr int   kMostLoose    = 160;    // loose pieces in the level at once: past this the oldest go
    static constexpr int   kMostPerBreak = 36;     // pieces one blow makes at most
    static constexpr float kSmallest     = 4e-4f;  // m2 a loose piece needs to be a body of its own (smaller: dust, glints)
    static constexpr float kSmallestHeld = 2e-3f;  // m2 a piece in place needs to be split again (smaller: it all comes away)
    static constexpr float kRestAfter    = 0.5f;   // s a loose piece lies all but still before it is put to sleep (thin slabs rock for ever)

    struct Piece {
        int                    serial = 0;
        int                    panel  = -1;
        std::vector<glm::vec2> outline;     // in the panel's own plane (x its width, y its height), round its middle
        glm::vec2              middle{0.0f};
        float                  area = 0.0f;
        int                    body = -1;
        bool                   loose = false;
        float                  age   = 0.0f;  // s since it came away
        float                  still = 0.0f;  // s it has lain all but still (put to sleep at kRestAfter)
    };
    // One blow that broke something: where, and the boxes (in the world) of what came away, for
    // the marks on them to go with them.
    struct Break {
        int       serial = 0;
        int       panel  = -1;
        glm::vec3 at{0.0f}, dir{0.0f};
        int       made = 0, loosened = 0, dust = 0;  // pieces it made; of all, how many came away; how many were too small to keep
        struct Box {
            glm::vec3 centre{0.0f}, half{0.0f};
            glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f};
        };
        std::vector<Box> gone;
    };

    // The panels as laid out in the level, each one piece, in this physics world (after a Reset:
    // the old world's bodies went with it).
    void Build(const std::vector<LevelPanel>& panels, PhysicsWorld& world);
    void Clear();
    // Something (a round) struck the piece that is this body at `point`, going `dir`, and left `spent`
    // J in it. The panel takes it; once it has taken its strength it breaks there. True if it broke.
    bool Strike(int body, const glm::vec3& point, const glm::vec3& dir, float spent, PhysicsWorld& world);
    // Breaks a panel's piece at a point whatever its strength (a blast; the tests).
    bool Shatter(int panel, const glm::vec3& point, const glm::vec3& dir, float spent, PhysicsWorld& world);
    void Update(float dt, PhysicsWorld& world);

    int                            PieceOfBody(int body) const;  // index in Pieces(), or -1
    const std::vector<Piece>&      Pieces() const { return pieces_; }
    const std::vector<LevelPanel>& Panels() const { return panels_; }
    float                          Damage(int panel) const { return panel >= 0 && panel < static_cast<int>(damage_.size()) ? damage_[static_cast<size_t>(panel)] : 0.0f; }
    float                          Strength(int panel) const;
    int                            Loose() const;
    int                            Held(int panel) const;  // pieces of it still in place
    // The last breaks (up to 64), oldest first, each with a serial that only grows: whoever draws
    // them keeps the last one it saw.
    const std::vector<Break>&      Breaks() const { return breaks_; }
    // Changes whenever a piece is made or goes (what draws them rebuilds then).
    int                            Version() const { return version_; }
    // Where a piece is in the world now: its middle, turned as it lies.
    Xform                          PoseOf(const Piece& piece, const PhysicsWorld& world) const;
    // A panel's place: its middle and turn.
    Xform                          PanelPose(int panel) const;
    int                            FindPanel(const std::string& name) const;

   private:
    int  AddPiece(int panel, const std::vector<glm::vec2>& outline, bool loose, PhysicsWorld& world, const glm::vec3& push, const glm::vec3& at, const glm::vec3& spin);
    void RemovePiece(size_t index, PhysicsWorld& world);
    void Loosen(size_t index, PhysicsWorld& world, const glm::vec3& push, const glm::vec3& at);
    bool Fracture(size_t piece, const glm::vec2& hit, const glm::vec3& point, const glm::vec3& dir, float spent, PhysicsWorld& world);
    void DropUnheld(int panel, PhysicsWorld& world, Break& b);
    void Reindex();
    float Rand();

    std::vector<LevelPanel>    panels_;
    std::vector<float>         damage_;
    std::vector<Piece>         pieces_;
    std::unordered_map<int, int> byBody_;
    std::vector<Break>         breaks_;
    int                        serial_ = 0, breakSerial_ = 0, version_ = 0;
    uint32_t                   rng_ = 20261205u;
};

// Cells of a convex outline round each seed (Voronoi), with distance measured `stretch` times shorter
// along `grain` (a unit vector in the plane): stretch 4 makes cells four times longer along the grain.
// Each cell is convex; together they cover the outline. Empty cells are left out.
std::vector<std::vector<glm::vec2>> CellsOf(const std::vector<glm::vec2>& outline, const std::vector<glm::vec2>& seeds, const glm::vec2& grain, float stretch);
float     OutlineArea(const std::vector<glm::vec2>& outline);
glm::vec2 OutlineMiddle(const std::vector<glm::vec2>& outline);
bool      InsideOutline(const std::vector<glm::vec2>& outline, const glm::vec2& p);

}  // namespace loco
