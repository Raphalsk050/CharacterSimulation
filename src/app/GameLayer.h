#pragma once
/**
 * GameLayer - The playable app: reads input, steps the Simulation, syncs the renderer, draws the
 * HUD and the debug tools.
 *
 * Environment variables (all optional), for running without a person at the keyboard:
 *   LOCO_QUIT_AT=<s>        close after <s> seconds
 *   LOCO_DEMO=1             the player runs a scripted tour of the level
 *   LOCO_DEMO=2             pose showcase: pistol, rifle, carrying, crouch, ragdoll, one after the other
 *   LOCO_DEMO=3             gallery: one pose per stage, each saved to LOCO_CAPTURE, then quit
 *   LOCO_CAMERA=front|side|front34   fixed inspection camera around the player
 *   LOCO_STATS=1            print frame time and image statistics to stdout before closing
 *   LOCO_CAPTURE=<dir>      save PNG screenshots into <dir> at LOCO_CAPTURE_TIMES=a,b,c (seconds)
 *   LOCO_TELEPORT=<marker>  start at a level marker (track, slope10, stairs, pickup, range, pile ...)
 *   LOCO_UI=0|1             debug panels closed/open at start
 *   LOCO_HUD=0              the picture alone: no crosshair, prompts, labels or debug lines
 *   LOCO_TIMESCALE=<k>      global time multiplier
 *   LOCO_TRACE=<file.csv>   one row per frame of play (timings, mouse, camera), for stutters
 */

#include "app/VideoRecorder.h"
#include <atomic>
#include <chrono>
#include <future>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "app/Audio.h"
#include "app/BagFitEditor.h"
#include "app/DevServer.h"
#include "app/MapLiveEdit.h"
#include "app/ProcessMemory.h"
#include "app/RenderWorld.h"
#include "app/SoundCloud.h"
#include "engine/Camera.h"
#include "engine/Layer.h"
#include "engine/ecs/Scene.h"
#include "sim/Simulation.h"
#include "world/SoundField.h"

struct ImDrawList;

namespace se {
class ImGuiLayer;
}

namespace loco {

class DebugUI;

struct DevOptions {
    float              quitAt = -1.0f, timeScale = 1.0f;
    bool               demo = false, stats = false;
    int                demoKind = 1;
    std::string        camera;
    int                ui = -1;
    bool               hud = true;  // LOCO_HUD=0: the picture alone (no crosshair, prompts, labels or debug lines)
    std::string        captureDir, teleport;
    std::string        record;                 // LOCO_RECORD: .mp4 to write
    bool               showShots = false;  // LOCO_SHOW_SHOTS: a line along each shot and a mark where it lands (to debug)
        bool tracers = true;  // LOCO_TRACERS=0: no bullet traces
        bool showPolice = false, showPoliceAsked = false;  // LOCO_SHOW_POLICE: each officer's part and state over its head
    int                recordFps = 30, recordHeight = 720, recordKbps = 2600;
    int                tourFrom = 0, tourTo = 99;  // LOCO_TOUR=a-b: segments of the tour to play
    std::vector<float> captureTimes;
    static DevOptions  FromEnvironment();
};

struct DebugDrawFlags {
    bool skeleton = false, feet = true, capsule = false, velocity = true, aim = true, ragdoll = false, labels = true, npcs = true, camera = false;
    // Where the feet are going to be put down, and the limits a planted foot is held to (see DrawDebug).
    bool footPlan = false;
    // Motion matching (F6): what the capsule is about to do against what the playing frame does.
    bool motionMatch = true;
    // The Physics panel's Ragdoll debug: every joint of a body off its animation, at its pivot, green
    // inside its limits, yellow within 5 deg of them, red past them (with how far).
    bool ragdollLimits = false;
};

// Shared between the layer and the debug panels.
struct GameState {
    float          timeScale = 1.0f;
    bool           paused = false, stepOnce = false, showUI = true, showHelp = true, mouseCaptured = true;
    DebugDrawFlags draw;
    float          frameMs = 0.0f, simMs = 0.0f, mouseSensitivity = 0.0010f;
    bool           resetRequested = false;
    // Clip preview (Animation Set panel)
    const Clip*    previewClip = nullptr;
    float          previewTime = 0.0f;
    bool           previewPlaying = true;
    std::string    previewSlot;
    // The level's baked acoustics and the cloud that shows them (the Sound field panel).
    SoundField*    soundField = nullptr;
    SoundCloud*    soundCloud = nullptr;
    std::string*   acousticsReport = nullptr;  // what the last bake (or read) did
};

class GameLayer : public se::Layer {
   public:
    GameLayer();
    ~GameLayer() override;

    void OnAttach() override;
    void OnDetach() override;
    void OnUpdate(float ts) override;
    void OnRender() override;
    void OnImGuiRender() override;

   private:
    PlayerControls ReadControls(float dt);
    PlayerControls DemoControls(float t);
    PlayerControls ShowcaseControls(float t);
    PlayerControls GalleryControls(float dt);
    PlayerControls WeaponGalleryControls(float dt);
    PlayerControls TourControls(float t);
    // LOCO_ISLANDS_PERF=1 on the archipelago: the camera held at a few views, then flown fast over
    // the map; frame times, what was drawn, memory, load times printed as "## islands_perf" lines;
    // then the program ends (loco_tests islands_perf runs it).
    void IslandsPerf(float ts);
    float readyIn_ = 0.0f;  // s from the start of loading to the first frame of the game
    MemoryNow memoryAtStart_;  // before anything was loaded
    bool           Pressed(int key) const { return keyDown_[key] && !keyPrev_[key]; }
    bool           MousePressed(int b) const { return mouseDown_[b] && !mousePrev_[b]; }
    void           DrawDebug();
    void           DrawHud();
    void           DrawUi();
    void           HandleEvents();
    void           RunDevHooks(float ts);
    void           PrintStats();
    void           SampleImage();

    se::Scope<se::Scene>            scene_;
    Simulation                      sim_;
    RenderWorld                     render_;
    Camera                          camera_;
    std::unique_ptr<se::ImGuiLayer> ownImGui_;
    bool                            bagFitSizeSaid_ = false;  // the editor's view sizes printed once
    std::unique_ptr<DebugUI>        ui_;
    BagFitEditor                    bagFit_;  // F8: fitting the worn bag by hand
    GameState                       state_;
    DevOptions                      dev_;
    bool                            ready_ = false, crouchToggle_ = false;
    glm::vec3                       lastEye_{0.0f}, lastLook_{0.0f, 0.0f, 1.0f};  // the camera, as last placed
    // Loading (OnAttach starts it, OnUpdate carries it on a step a frame): 0 the simulation, on its
    // own thread; 1.. the steps of what is drawn; -1 it failed.
    std::future<bool>                     loading_;
    int                                   loadStage_ = 0;
    std::chrono::steady_clock::time_point loadStarted_;
    // Set by the simulation's thread once the level is laid out (SimOptions::levelReady): the sky
    // and the plants (RenderWorld::kStepsBeforeSimulation) are then made while the animations
    // still load.
    std::atomic<bool>                     levelLaidOut_{false};
    int                                   stepsDoneEarly_ = 0;
    void                                  RunInitStep(int step);
    static void                           PrintCacheStats(const char* prefix);
    bool                                  ContinueLoading();
    const char*                           LoadingWhat() const;
    GaitLatch                       gait_;
    std::string                     error_;

    bool keyDown_[512] = {}, keyPrev_[512] = {}, mouseDown_[3] = {}, mousePrev_[3] = {};
    bool padPrev_[16] = {};

    double             realTime_ = 0.0;
    int                frames_ = 0;
    int                handKeys_ = 0;  // keys pressed by hand in a run that quits by itself
    size_t             nextCapture_ = 0;
    int                screenshot_ = 0;
    std::FILE*                            trace_ = nullptr;  // LOCO_TRACE
    std::chrono::steady_clock::time_point traceFrame_{};
    float                                 traceUpdateMs_ = 0.0f, traceSubmitMs_ = 0.0f;
    float                                 traceRenderMs_[4] = {};  // of the submit: scene, debug shapes, their flush, panels
    glm::vec2                             traceMouse_{0.0f};
    void                                  TraceFrame();
    std::vector<float> frameTimes_;
    std::vector<float> simTimes_;
    std::vector<float> shadowGpu_;  // ms the GPU spent on the sun's shadow maps, each frame (SceneRenderer stats)
    std::vector<float> depthGpu_, sceneGpu_, afterGpu_, prepassGpu_, localGiGpu_;  // and on the G-buffer and its passes, the picture, what follows it
    double drawCalls_ = 0.0, drawObjects_ = 0.0, drawOffScreen_ = 0.0;  // the scene pass's, summed over drawFrames_
    int    drawFrames_ = 0;
    uint32_t           shadowCasters_ = 0, shadowCulled_ = 0, sunMapDrawn_ = 0;  // ... and what went into them, the last frame that drew any
    std::vector<float> phaseTimes_[2];  // LOCO_SPIN: frame times with the camera still and swinging
    bool               spinning_ = false;
    struct ImageSample {
        float time, mean, stddev, dark, bright, characterContrast;
    };
    std::vector<ImageSample> imageSamples_;
    float                    nextImageSample_ = 2.0f;
    glm::vec3                lastShotDir_{0.0f, 0.0f, 1.0f};
    bool                     lastShotTracer_ = false;  // the last round fired was a tracer
    std::vector<int>         shotsBy_;                 // rounds each character has fired (every fourth of a long gun's is a tracer)
    float                    hitMarker_ = 0.0f;
    int                      galleryStage_ = 0;
    float                    galleryTime_  = 0.0f;
    std::string              galleryShot_;
    std::vector<glm::vec3>   weaponGalleryAt_;  // LOCO_DEMO=5: where each model floats
    // The weapon wheel: Tab held opens it, the mouse points at a slice, letting go takes that one
    // out (1..8 pick straight away). A quick tap still frees the mouse.
    struct WeaponWheel {
        bool      open = false;
        float     held = -1.0f;   // s Tab has been down, -1 while up
        glm::vec2 pointer{0.0f};  // mouse travel since it opened (pixels)
        int       hover = -1;     // slice under the pointer: 0 unarmed, 1.. Weapons::All()
        int       pick  = -1;     // the WeaponModel to take out on the next step, -1 none
        bool      pad   = false;  // opened from the controller (its left bumper): the right stick points
    } wheel_;
    // What there is to hear (world/Sound.h), and the loudspeaker that plays it.
    SoundDirector            soundDirector_;
    // The level's acoustics, baked (or read from cache/) as it loads; the cloud that draws them.
    SoundField               soundField_;
    SoundCloud               soundCloud_;
    std::string              acousticsReport_;
    std::vector<Sound>       heard_;
    std::vector<EngineSound> engines_;
    Audio                    audio_;
    bool fly_ = false;       // V: the player is carried where the camera looks, through anything (to look at a place)
    bool leaving_ = false;   // a pad to another level was stood on: the game is starting again there
    bool padRun_ = false, padThrow_ = false;  // the controller: running (a click of the left stick), a throw asked for
    static constexpr float kWheelOpenAfter = 0.18f;  // s held before it opens (a tap frees the mouse)
    void                   UpdateWeaponWheel(float dt);
    void                   DrawWeaponWheel(ImDrawList* dl, const glm::vec2& centre);
    // Tour and recording.
    VideoRecorder            recorder_;
    std::vector<uint8_t>     recordPixels_;
    bool                     recordFailed_ = false;
    int                      recordTick_ = 0, tourSegment_ = -1;
    float                    tourPrev_ = 0.0f;
    int                      tourPick_ = -1, tourTarget_ = -1, tourHeldAt_ = -1;  // segment 51: which pick, its prop, the one last seen taken
    int                      tourLap_  = 0;  // the city lap: the next point to drive to
    int                      tourStarts_ = 0;      // climbs started before the current shot of the course
    bool                     tourPressed_ = false; // its jump has been pressed
    bool                     playerMM_ = true;     // motion matching for the player (F7; LOCO_MM=0: off)
    std::string              caption_;
    // Tour: the shove being shown (an arrow in the world and a line under the caption).
    glm::vec3                shoveFrom_{0.0f}, shoveTo_{0.0f};
    float                    shoveUntil_ = -1.0f, arrowUntil_ = -1.0f;
    std::string              shoveText_;
    // Embedded HTTP dev server (MapLiveEdit port 7890 + Workbench/RAG).
    std::unique_ptr<DevServer>   devServer_;
    std::unique_ptr<MapLiveEdit> liveEdit_;
};

}  // namespace loco
