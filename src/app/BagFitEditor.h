#pragma once
/**
 * BagFitEditor - fitting a worn bag by hand (F8): where it sits on the back and where its strap
 * runs over the body (world/BagWear.h), with move and turn gizmos (ImGuizmo) on the bag, the
 * strap's ends and every point of it, a free camera, undo, and save to
 * assets/props/<model>.wear.json. The player stands still while it is open.
 *
 * Camera: right mouse held looks round, with W A S D to fly and Q E down and up (Shift faster,
 * the wheel while held sets the speed); the wheel alone moves towards the pivot; middle mouse
 * pans; Alt + left mouse orbits the pivot; F puts the selected thing in front of it.
 * Gizmo: W moves, E turns (the bag; on the strap, about its run), left mouse on a marker picks it
 * (ImGui's own click and cursor, the space the markers are drawn in), Ctrl snaps.
 * P stops and starts the body (stopped when it opens); closing saves what was changed.
 * A menu bar along the top of the screen holds all of it (File, Edit, Pick, Gizmo, View, Bag,
 * Help); the panel shows the picked thing's numbers.
 */

#include <string>
#include <vector>

#include "core/Math.h"
#include "world/BagWear.h"

namespace loco {

class Simulation;
class Character;

class BagFitEditor {
   public:
    enum class Pick { Bag, End0, End1, Point };
    struct Marker {
        Pick      pick;
        int       index;
        glm::vec3 at;
    };

    struct Input {
        glm::vec2 mouse{0.0f};       // the cursor (pixels)
        glm::vec2 mouseDelta{0.0f};  // pixels this frame
        float     scroll = 0.0f;
        bool      left = false, right = false, middle = false;
        bool      w = false, a = false, s = false, d = false, q = false, e = false;
        bool      wPressed = false, ePressed = false, fPressed = false, zPressed = false, yPressed = false, sPressed = false;
        bool      shift = false, ctrl = false, alt = false;
        bool      uiWantsMouse = false, uiWantsKeys = false;
    };

    bool Open() const { return open_; }
    void Toggle(Simulation& sim, const glm::vec3& eye, const glm::vec3& forward);

    // Each frame while open: the camera and the keys (before the view is set).
    void Update(float dt, const Input& in, Simulation& sim);
    bool      CameraActive() const { return open_ && freeCam_; }
    glm::vec3 Eye() const { return eye_; }
    glm::vec3 Forward() const;

    // The panel, the gizmo and the markers (inside the ImGui frame).
    void Draw(Simulation& sim, const glm::mat4& view, const glm::mat4& proj);

    // Asked of the player this frame by the panel (take the bag off).
    bool TakeDrop() {
        const bool d = wantDrop_;
        wantDrop_    = false;
        return d;
    }

    // The bag, the strap's ends and its points where they are now (empty: no bag worn).
    std::vector<Marker> MarkersNow(Simulation& sim) const;
    // A click at `mouse` (pixels from the top left of a `display`-sized view through `viewProj`):
    // the nearest marker within `reach` pixels is picked. False (the pick kept) when none is.
    // `origin`: where the view's top left is in ImGui's coordinates (with ImGui viewports on, the
    // desktop's: the window's place on it).
    bool PickAt(Simulation& sim, const glm::mat4& viewProj, const glm::vec2& display, const glm::vec2& mouse, float reach = 14.0f,
                const glm::vec2& origin = glm::vec2(0.0f));
    // `p` on the screen, as the markers are drawn and picked (false: behind the eye).
    static bool ToScreen(const glm::mat4& viewProj, const glm::vec2& display, const glm::vec2& origin, const glm::vec3& p, glm::vec2& out);
    // The nearest free bag put on the player (the player put by it).
    void PutOnNearest(Simulation& sim);
    // The body held still while fitting (P).
    bool PausesBody() const { return open_ && pause_; }
    void TogglePause() { pause_ = !pause_; }
    Pick Picked() const { return pick_; }
    int  PickedIndex() const { return index_; }

   private:
    BagWears::Entry*    Entry(Simulation& sim, std::string* model = nullptr) const;
    std::vector<Marker> Markers(Simulation& sim, const BagWear& wear) const;
    bool                SelectedWorld(Simulation& sim, const BagWear& wear, glm::mat4& out) const;
    void                ApplyWorld(Simulation& sim, BagWear& wear, const glm::mat4& world);
    glm::vec3           Pivot(Simulation& sim) const;
    glm::vec3           Along(Simulation& sim, const BagWear& wear) const;  // the strap's run at the picked end or point
    float*              Twist(BagWear& wear) const;                         // its turn about the run there (null: the bag)
    void                Panel(Simulation& sim, BagWears::Entry& entry, const std::string& model);
    void                Menu(Simulation& sim, BagWears::Entry* entry, const std::string& model);
    void                TrackUndo(const BagWear& now);
    // What the menu, the panel and the keys do.
    void Save(BagWears::Entry& entry, const std::string& model);
    void ReloadFile(Simulation& sim, BagWears::Entry& entry, const std::string& model);
    void Default(Simulation& sim, BagWears::Entry& entry);
    void Undo(BagWears::Entry& entry);
    void Redo(BagWears::Entry& entry);
    void AddPoint(Simulation& sim, BagWears::Entry& entry);  // after the picked one, half way to the next
    void RemovePoint(BagWears::Entry& entry);
    void MovePoint(BagWears::Entry& entry, int by);  // earlier (-1) or later (+1) along the strap
    void Focus(Simulation& sim);

    bool      open_ = false, freeCam_ = true, showPanel_ = true, pause_ = true, dirty_ = false;
    glm::vec3 eye_{0.0f};
    float     yaw_ = 0.0f, pitch_ = 0.0f;  // degrees (yaw 0 looks along +x)
    float     speed_ = 1.5f;               // m/s flying
    glm::vec3 pivot_{0.0f};
    bool      orbiting_ = false;

    Pick pick_  = Pick::Bag;
    int  index_ = 0;
    bool turn_  = false;   // the gizmo turns (else moves)
    bool local_ = true;
    bool snap_  = false;
    float snapMove_ = 0.01f, snapTurn_ = 5.0f;

    bool                 wantDrop_ = false;
    std::vector<BagWear> undo_, redo_;
    BagWear              last_;
    bool                 haveLast_ = false, changing_ = false;
    std::string          status_;
    glm::vec2            display_{1.0f};
};

}  // namespace loco
