#pragma once
/**
 * DebugUI - Dear ImGui panels for looking inside the character while it moves:
 *   Character      state machine, speeds, every tuning value
 *   Animation      clips in the blend and their weights, gait phase, contacts, layer weights,
 *                  rolling plots of the quality metrics (foot slide, pose pops, aim error ...)
 *   Animation Set  the slot -> clip table; swap a take, reload, save, preview a clip on the player
 *   Physics        ragdoll controls, NPC list, spawn props, reaction tuning
 *   Camera/Render  camera feel, lighting, debug drawing, time scale, pause/step
 *   Sound field    the baked acoustics: bake again, and the cloud that draws them
 *   Performance    frame and simulation time
 */

#include <string>
#include <vector>

#include "app/GameLayer.h"

namespace loco {

class DebugUI {
   public:
    void Draw(Simulation& sim, RenderWorld& render, GameState& state);
    void PushFrame(Simulation& sim, const GameState& state);

   private:
    struct Plot {
        std::vector<float> v;
        int                head = 0;
        void               Push(float x, int capacity = 240) {
            if (static_cast<int>(v.size()) < capacity) {
                v.push_back(x);
            } else {
                v[head] = x;
                head    = (head + 1) % capacity;
            }
        }
        float Max() const;
    };
    void Character(Simulation& sim, GameState& state);
    void Animation(Simulation& sim, RenderWorld& render);
    void AnimSetPanel(Simulation& sim, GameState& state);
    void Physics(Simulation& sim, GameState& state);
    void RagdollDebug(Simulation& sim, GameState& state);
    void LightBake(Simulation& sim, RenderWorld& render);
    void SoundFieldPanel(Simulation& sim, GameState& state);
    void CameraRender(Simulation& sim, RenderWorld& render, GameState& state);
    void Performance(Simulation& sim, RenderWorld& render, const GameState& state);
    void PlotLine(const char* label, const Plot& plot, float scaleMax, const char* unit);

    bool showCharacter_ = true, showAnimation_ = true, showAnimSet_ = false, showPhysics_ = false, showCamera_ = false, showPerf_ = true, showBake_ = false, showSound_ = false;
    int  bakeQuality_ = -1;
    Plot slide_, accel_, aimError_, stretch_, speed_, frameMs_, simMs_, footError_, pelvis_, energy_;
    int  selectedSlot_ = -1, spawnType_ = 0, teleportPick_ = -1;
    char teleportFilter_[64] = {};
    char fileBuffer_[260] = {};
    float reloadTimer_ = 0.0f;
    std::string status_;
    // Ragdoll debug: the body looked at, the furthest each of its joints went past its limits since
    // it was let go, left and right edited alike, and the muscles as they were (to go back to).
    int              ragdollPick_ = 0;
    float            ragdollWorst_[16] = {};
    bool             ragdollWasSim_ = false, ragdollMirror_ = true, ragdollHaveBase_ = false, ragdollMusclesSet_ = false;
    // NPCs kept calm while the window is open (no running off scared), and how they were before.
    bool             ragdollCalm_ = true, ragdollWasOpen_ = false, ragdollReactWas_ = false;
    ActiveBodyTuning ragdollBase_;
};

}  // namespace loco
