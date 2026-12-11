#include "app/GameLayer.h"

#include "app/Relaunch.h"

#include <algorithm>
#include <chrono>
#include <functional>
#include <future>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <tuple>

#include <GLFW/glfw3.h>
#include <glad/glad.h>
#include <imgui.h>

#include "app/DebugUI.h"
#include "app/IslandsRender.h"
#include "app/NatureRender.h"
#include "app/ProcessMemory.h"
#include "world/Islands.h"
#include "world/TerrainPaint.h"
#include "world/WeaponBake.h"
#include "engine/renderer/AutoClusters.h"
#include "engine/renderer/ClusterRenderer.h"
#include "engine/Application.h"
#include "engine/ImGuiLayer.h"
#include "engine/core/DiskCache.h"
#include "engine/core/LoadProfile.h"
#include "engine/renderer/Texture.h"
#include "engine/Log.h"
#include "engine/debug/DebugRenderer.h"
#include "engine/input/GamepadManager.h"
#include "engine/input/InputManager.h"
#include "engine/input/MouseCodes.h"
#include "engine/perf/PerfOverlay.h"
#include "engine/ui/native/font/UIFontManager.h"

namespace loco {

namespace {

const int kTrackedKeys[] = {se::Key::W,    se::Key::A,   se::Key::S,  se::Key::D,  se::Key::Space, se::Key::LeftShift, se::Key::LeftControl, se::Key::LeftAlt,
                            se::Key::C,    se::Key::E,   se::Key::G,  se::Key::Q,  se::Key::R,     se::Key::X,         se::Key::K,           se::Key::H,
                            se::Key::P,    se::Key::Tab, se::Key::F1, se::Key::F2, se::Key::F3, se::Key::F4, se::Key::F5,    se::Key::F12,       se::Key::D1,          se::Key::D2,
                            se::Key::D3,   se::Key::F,   se::Key::D4, se::Key::D5, se::Key::D6,    se::Key::D7,        se::Key::D8,        se::Key::D9,
                            se::Key::N,    se::Key::V,   se::Key::M,  se::Key::F6, se::Key::F7, se::Key::D0,
                            se::Key::F8,   se::Key::Z,   se::Key::Y,  se::Key::L,  se::Key::F9, se::Key::U};
constexpr int kWheelSlices = 10;  // unarmed and the nine models (the last on key 0)

WeaponModel WheelModel(int slice) {
    const std::vector<WeaponModel> all = Weapons::All();
    return slice >= 1 && slice <= static_cast<int>(all.size()) ? all[static_cast<size_t>(slice - 1)] : WeaponModel::None;
}

std::string Env(const char* name) {
    char*  value = nullptr;
    size_t len   = 0;
    if (_dupenv_s(&value, &len, name) != 0 || !value) return {};
    std::string out(value);
    std::free(value);
    return out;
}

float ParseFloat(const std::string& text, float fallback) {
    if (text.empty()) return fallback;
    char* end   = nullptr;
    float value = std::strtof(text.c_str(), &end);
    return end != text.c_str() ? value : fallback;
}

// --- Minimal PNG writer (stored deflate blocks), enough for screenshots ----------------------
uint32_t Crc32(const uint8_t* data, size_t len) {
    static uint32_t table[256];
    static bool     ready = false;
    if (!ready) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            table[i] = c;
        }
        ready = true;
    }
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) crc = table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
    return crc ^ 0xFFFFFFFFu;
}
void PutU32(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(uint8_t(v >> 24));
    out.push_back(uint8_t(v >> 16));
    out.push_back(uint8_t(v >> 8));
    out.push_back(uint8_t(v));
}
void Chunk(std::ofstream& file, const char* type, const std::vector<uint8_t>& data) {
    std::vector<uint8_t> buf;
    PutU32(buf, static_cast<uint32_t>(data.size()));
    buf.insert(buf.end(), type, type + 4);
    buf.insert(buf.end(), data.begin(), data.end());
    PutU32(buf, Crc32(buf.data() + 4, buf.size() - 4));
    file.write(reinterpret_cast<const char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
}
bool ReadFrontBuffer(std::vector<uint8_t>& pixels, int& width, int& height) {
    GLint viewport[4] = {0, 0, 0, 0};
    glGetIntegerv(GL_VIEWPORT, viewport);
    width  = viewport[2];
    height = viewport[3];
    if (width <= 0 || height <= 0) return false;
    pixels.resize(static_cast<size_t>(width) * height * 3);
    glReadBuffer(GL_FRONT);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
    glReadBuffer(GL_BACK);
    return true;
}
// `scale` > 1 box-filters the image down (thumbnails for quick checks).
bool SavePng(const std::string& path, int scale = 1) {
    std::vector<uint8_t> pixels;
    int                  width = 0, height = 0;
    if (!ReadFrontBuffer(pixels, width, height)) return false;
    if (scale > 1) {
        int                  w = width / scale, h = height / scale;
        std::vector<uint8_t> small(static_cast<size_t>(w) * h * 3);
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                int acc[3] = {0, 0, 0};
                for (int dy = 0; dy < scale; ++dy) {
                    for (int dx = 0; dx < scale; ++dx) {
                        const uint8_t* p = &pixels[(static_cast<size_t>(y * scale + dy) * width + (x * scale + dx)) * 3];
                        acc[0] += p[0], acc[1] += p[1], acc[2] += p[2];
                    }
                }
                uint8_t* o = &small[(static_cast<size_t>(y) * w + x) * 3];
                for (int k = 0; k < 3; ++k) o[k] = static_cast<uint8_t>(acc[k] / (scale * scale));
            }
        }
        pixels.swap(small);
        width  = w;
        height = h;
    }
    std::vector<uint8_t> raw;
    raw.reserve((static_cast<size_t>(width) * 3 + 1) * height);
    for (int y = height - 1; y >= 0; --y) {
        raw.push_back(0);
        const uint8_t* row = pixels.data() + static_cast<size_t>(y) * width * 3;
        raw.insert(raw.end(), row, row + static_cast<size_t>(width) * 3);
    }
    std::vector<uint8_t> z = {0x78, 0x01};
    uint32_t             a = 1, b = 0;
    for (uint8_t v : raw) {
        a = (a + v) % 65521u;
        b = (b + a) % 65521u;
    }
    for (size_t pos = 0; pos < raw.size();) {
        size_t len  = std::min<size_t>(65535, raw.size() - pos);
        bool   last = pos + len == raw.size();
        z.push_back(last ? 1 : 0);
        z.push_back(uint8_t(len & 0xFF));
        z.push_back(uint8_t(len >> 8));
        z.push_back(uint8_t(~len & 0xFF));
        z.push_back(uint8_t((~len >> 8) & 0xFF));
        z.insert(z.end(), raw.begin() + pos, raw.begin() + pos + len);
        pos += len;
    }
    PutU32(z, (b << 16) | a);
    std::ofstream file(path, std::ios::binary);
    if (!file) return false;
    const uint8_t signature[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    file.write(reinterpret_cast<const char*>(signature), 8);
    std::vector<uint8_t> ihdr;
    PutU32(ihdr, static_cast<uint32_t>(width));
    PutU32(ihdr, static_cast<uint32_t>(height));
    ihdr.insert(ihdr.end(), {8, 2, 0, 0, 0});
    Chunk(file, "IHDR", ihdr);
    Chunk(file, "IDAT", z);
    Chunk(file, "IEND", {});
    return true;
}

void DrawBoxLines(const Xform& x, const glm::vec3& h, const glm::vec3& color) {
    auto&     dbg = se::DebugRenderer::Get();
    glm::vec3 p[8];
    for (int i = 0; i < 8; ++i) p[i] = x.Apply({(i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y, (i & 4) ? h.z : -h.z});
    const int e[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (auto& k : e) dbg.DrawLine(p[k[0]], p[k[1]], color);
}

void DrawCapsuleLines(const Xform& x, float radius, float segment, const glm::vec3& color) {
    auto&     dbg = se::DebugRenderer::Get();
    glm::vec3 a = x.Apply({0.0f, -segment * 0.5f, 0.0f}), b = x.Apply({0.0f, segment * 0.5f, 0.0f});
    glm::vec3 axis = SafeNormalize(b - a, kUp);
    dbg.DrawCircle(a, radius, color, axis, 12);
    dbg.DrawCircle(b, radius, color, axis, 12);
    glm::vec3 side = SafeNormalize(glm::cross(axis, std::abs(axis.y) < 0.9f ? kUp : glm::vec3(1, 0, 0)), glm::vec3(1, 0, 0));
    glm::vec3 fwd  = glm::cross(axis, side);
    for (const glm::vec3& d : {side, -side, fwd, -fwd}) dbg.DrawLine(a + d * radius, b + d * radius, color);
}

}  // namespace

DevOptions DevOptions::FromEnvironment() {
    DevOptions o;
    o.quitAt     = ParseFloat(Env("LOCO_QUIT_AT"), -1.0f);
    o.timeScale  = ParseFloat(Env("LOCO_TIMESCALE"), 1.0f);
    {
        const std::string demo = Env("LOCO_DEMO");
        o.demo                 = demo == "1" || demo == "2" || demo == "3" || demo == "4" || demo == "5";
        o.demoKind             = o.demo ? demo[0] - '0' : 1;
    }
    o.record       = Env("LOCO_RECORD");
    o.showShots    = !Env("LOCO_SHOW_SHOTS").empty();
    o.tracers      = Env("LOCO_TRACERS") != "0";  // bullets' traces and ricochets (on unless 0)
    o.showPoliceAsked = !Env("LOCO_SHOW_POLICE").empty();  // over each officer: its part in the squad, and what it is doing
    o.showPolice      = o.showPoliceAsked;
    o.recordFps    = std::clamp(static_cast<int>(ParseFloat(Env("LOCO_RECORD_FPS"), 30.0f)), 10, 60);
    o.recordHeight = static_cast<int>(ParseFloat(Env("LOCO_RECORD_HEIGHT"), 720.0f));
    o.recordKbps   = static_cast<int>(ParseFloat(Env("LOCO_RECORD_KBPS"), 2600.0f));
    {
        std::string tour = Env("LOCO_TOUR");  // "a-b", segments counted from 0
        size_t      dash = tour.find('-');
        if (!tour.empty()) {
            o.tourFrom = static_cast<int>(ParseFloat(tour.substr(0, dash), 0.0f));
            o.tourTo   = dash == std::string::npos ? o.tourFrom : static_cast<int>(ParseFloat(tour.substr(dash + 1), 99.0f));
        }
    }
    o.camera     = Env("LOCO_CAMERA");
    o.stats      = Env("LOCO_STATS") == "1";
    o.captureDir = Env("LOCO_CAPTURE");
    o.teleport   = Env("LOCO_TELEPORT");
    std::string ui = Env("LOCO_UI");
    o.ui         = ui.empty() ? -1 : (ui == "1" ? 1 : 0);
    o.hud        = Env("LOCO_HUD") != "0";
    std::stringstream times(Env("LOCO_CAPTURE_TIMES"));
    std::string       item;
    while (std::getline(times, item, ',')) {
        float t = ParseFloat(item, -1.0f);
        if (t >= 0.0f) o.captureTimes.push_back(t);
    }
    return o;
}

GameLayer::GameLayer() : se::Layer("GameLayer") {}
GameLayer::~GameLayer() = default;

void GameLayer::OnAttach() {
    se::Layer::OnAttach();
    dev_      = DevOptions::FromEnvironment();
    state_.soundField = &soundField_, state_.soundCloud = &soundCloud_, state_.acousticsReport = &acousticsReport_;
    // LOCO_SOUND_CLOUD=source|reverb|decay|closed: the sound cloud on from the start
    // (LOCO_SOUND_CLOUD_BAND=low|mid|high, the middle unless said).
    if (const std::string cloud = Env("LOCO_SOUND_CLOUD"); !cloud.empty()) {
        using M = SoundCloud::Mode;
        soundCloud_.SetMode(cloud == "source" ? M::Source : cloud == "reverb" ? M::Reverb : cloud == "decay" ? M::Decay : cloud == "closed" ? M::Closed : M::Off);
        const std::string band = Env("LOCO_SOUND_CLOUD_BAND");
        soundCloud_.settings.band = band == "low" ? 0 : band == "high" ? 2 : 1;
    }
    playerMM_ = Env("LOCO_MM") != "0";
    if (const std::string path = Env("LOCO_TRACE"); !path.empty()) {
        if (fopen_s(&trace_, path.c_str(), "w") != 0) trace_ = nullptr;
        if (trace_)
            std::fprintf(trace_, "clock,frame,interval_ms,update_ms,sim_ms,submit_ms,rest_ms,mouse_dx,mouse_dy,yaw_deg,pitch_deg,cam_dist,aim,speed,state,focused,captured,ui,"
                                 "scene_ms,debug_ms,flush_ms,panels_ms,physics_ms,npcs_ms,ragdolls,shots,cam_x,cam_y,cam_z,car_x,car_y,car_z,car_yaw\n");
    }
    scene_ = se::CreateScope<se::Scene>("Locomotion Lab", se::SceneSettings{.EnablePhysics = false});
    se::Application::Get().SetActiveScene(scene_.get());
    scene_->SetActiveCamera(&camera_);
    se::perf::PerfOverlay::SetVisible(false);
    se::ui::UIFontManager::Get().Initialize();  // the debug renderer's 3D labels need it

    if (!ImGui::GetCurrentContext()) {
        ownImGui_ = std::make_unique<se::ImGuiLayer>("loco_lab");
        ownImGui_->SetWindow(static_cast<GLFWwindow*>(se::Application::Get().GetWindow().GetNativeWindow()));
        ownImGui_->OnAttach();
    }
    ui_               = std::make_unique<DebugUI>();
    state_.timeScale  = dev_.timeScale;
    state_.showUI     = dev_.ui < 0 ? true : dev_.ui == 1;
    // Run by a script (main.cpp puts it on another monitor): the mouse stays the user's.
    bool automated    = dev_.demo || !dev_.captureDir.empty() || !dev_.record.empty() || dev_.quitAt > 0.0f;
    state_.mouseCaptured = !automated;
    state_.showHelp   = !automated;
    // Raw mouse: a mouse reporting thousands of times a second otherwise stalls frames while the
    // camera turns. LOCO_RAW_MOUSE=0 for the old way.
    se::InputManager::Get().SetRawMouseMotion(Env("LOCO_RAW_MOUSE") != "0");
    se::InputManager::Get().SetCursorMode(automated ? se::CursorMode::Normal : se::CursorMode::Locked);
    // The game itself is made while the window already draws (a loading screen): the simulation
    // (the animations, the level, its people and cars: no drawing in it) on a thread of its own,
    // then what is drawn, a step a frame. Nothing waits for it with the window frozen.
    loadStarted_ = std::chrono::steady_clock::now();
    memoryAtStart_ = ProcessMemory();
    loadStage_   = 0;
    stepsDoneEarly_ = 0;
    levelLaidOut_.store(false);
    loading_     = std::async(std::launch::async, [this] {
        SimOptions options;
        options.level = Env("LOCO_LEVEL");  // "city": the city; unset: the test level
        options.levelReady = [this] { levelLaidOut_.store(true, std::memory_order_release); };
        // Shot, the player flinches and stays up; a burst, a load of shot or rounds in the legs
        // are what put them down (LOCO_PLAYER_SHOCK=0: any round does, as it does the others).
        options.playerBulletShock = ParseFloat(Env("LOCO_PLAYER_SHOCK"), 75.0f);
        // The others the same, sooner (LOCO_NPC_SHOCK): a pistol round or two is flinched at; a
        // burst, a load of shot, three rounds in the legs, and they are down.
        options.npcBulletShock = ParseFloat(Env("LOCO_NPC_SHOCK"), 45.0f);
        options.npcsReact      = Env("LOCO_NPCS_REACT") != "0";
        // The police yard keeps six officers on their feet: each one who falls is made up for, a
        // few seconds later, by one who comes in out of sight (LOCO_POLICE_KEEP: how many; 0, none).
        options.policeKeep = options.level == "police" ? static_cast<int>(ParseFloat(Env("LOCO_POLICE_KEEP"), 6.0f)) : 0;
        if (!sim_.Init(options, &error_)) return false;
        // The level's acoustics (world/SoundField): read from cache/, else baked here, where
        // nothing steps the physics meanwhile. LOCO_ACOUSTICS=0: none (the sound as it was).
        if (Env("LOCO_ACOUSTICS") != "0") {
            soundField_.Build(sim_, &acousticsReport_);
            std::printf("## start: %s%c", acousticsReport_.c_str(), 10);
        }
        return true;
    });
}

// The engine's cache of worked-out data so far, and the digest of what it gave out (the same with
// SE_CACHE=0, else the cache is wrong: scripts\load_times.ps1 -CacheCheck).
void GameLayer::PrintCacheStats(const char* prefix) {
    const se::DiskCache::Stats c = se::DiskCache::GetStats();
    std::printf("%s cache: %llu read (%.0f MB), %llu missed, %llu rejected, %llu written (%.0f MB)%c", prefix, static_cast<unsigned long long>(c.hits),
                static_cast<double>(c.bytesRead) / 1048576.0, static_cast<unsigned long long>(c.misses), static_cast<unsigned long long>(c.rejected),
                static_cast<unsigned long long>(c.writes), static_cast<double>(c.bytesWritten) / 1048576.0, 10);
    std::printf("%s digest: %016llx of %llu results%c", prefix, static_cast<unsigned long long>(c.digest), static_cast<unsigned long long>(c.results), 10);
}

// One of the steps of what is drawn (RenderWorld::InitStep), timed.
void GameLayer::RunInitStep(int step) {
    const std::string stage = std::string("render: ") + RenderWorld::InitStepName(step);
    const std::string gpu   = stage + " (gpu catching up)";
    {
        se::LoadProfile::Scope timed(stage.c_str());
        render_.InitStep(*scene_, sim_, step);
        // The step's textures, decoded meanwhile on the engine's workers, to the GPU now: not in
        // the middle of the first frames.
        se::Texture::FinishLoads();
    }
    // What the step gave the GPU to do (cubemaps of the skies and rooms, mip chains) done here,
    // under the loading screen, and counted as this step's: else the first frame of the game
    // waits for all of it.
    {
        se::LoadProfile::Scope timed(gpu.c_str());
        glFinish();
    }
}

// One step of making the game (GameLayer::OnAttach). True once it is ready to play.
bool GameLayer::ContinueLoading() {
    if (loadStage_ < 0) return false;  // it failed: the reason is on the screen
    if (loadStage_ == 0) {
        // The sky and the plants while the animations load: they read nothing of the level but
        // what its layout fixed (RenderWorld::kStepsBeforeSimulation), a step a frame.
        static const bool serial = Env("LOCO_LOAD_SERIAL") == "1";  // (one thing after another, to measure)
        if (!serial && stepsDoneEarly_ < RenderWorld::kStepsBeforeSimulation && levelLaidOut_.load(std::memory_order_acquire)) {
            RunInitStep(stepsDoneEarly_);
            ++stepsDoneEarly_;
            return false;
        }
        // (Waited for a moment each frame, not looked at and left: a loading screen drawn as fast as
        // the machine can takes the processor from the very thing being waited for.)
        if (loading_.wait_for(std::chrono::milliseconds(30)) != std::future_status::ready) return false;
        if (!loading_.get()) {
            SE_LOG_ERROR("[loco] simulation failed to start: {}", error_);
            loadStage_ = -1;
            return false;
        }
        std::printf("## start: simulation %.2f s%c", std::chrono::duration<float>(std::chrono::steady_clock::now() - loadStarted_).count(), 10);
        loadStage_ = 1 + stepsDoneEarly_;
        return false;  // (a frame is drawn that says what comes next)
    }
    const int step = loadStage_ - 1;
    if (step < RenderWorld::kInitSteps) {
        RunInitStep(step);
        ++loadStage_;
        return false;
    }
    if (!dev_.teleport.empty()) sim_.TeleportPlayerTo(dev_.teleport);
    // LOCO_SPAWN=x,y,z[,yaw]: start the player there (the map editor's Play puts the player at the
    // 3D cursor or under the viewport camera). yaw in radians, 0 facing +Z.
    if (const std::string at = Env("LOCO_SPAWN"); !at.empty()) {
        float v[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        int   n    = std::sscanf(at.c_str(), "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
        if (n >= 3) {
            sim_.TeleportPlayer({v[0], v[1], v[2]}, n >= 4 ? v[3] : sim_.Camera().Yaw());
            std::printf("## spawn: player at %.2f %.2f %.2f (LOCO_SPAWN)\n", v[0], v[1], v[2]);
        } else {
            std::printf("## spawn: LOCO_SPAWN='%s' is not x,y,z[,yaw]; ignored\n", at.c_str());
        }
    }
    // The loudspeaker. (Not on a run made by a script: those are looked at, not listened to.
    // LOCO_AUDIO=1 for one that is; =0 for none at all. LOCO_VOLUME=0..1.)
    {
        const bool        scripted = dev_.demo || !dev_.captureDir.empty() || !dev_.record.empty() || dev_.quitAt > 0.0f;
        const std::string asked    = Env("LOCO_AUDIO");
        // (LOCO_AUDIO_WAV=<file.wav>: what would be heard mixed into memory and written there at
        // the end, nothing played; LOCO_AUDIO_HRTF=1/0 as headphones would have it.)
        if (const std::string wav = Env("LOCO_AUDIO_WAV"); !wav.empty()) {
            SE_LOAD_SCOPE("audio: init");
            const std::string hrtf = Env("LOCO_AUDIO_HRTF");
            audio_.InitRecording(AssetPath("sounds"), wav, hrtf == "1" ? 1 : hrtf == "0" ? 0 : -1);
            if (const std::string volume = Env("LOCO_VOLUME"); !volume.empty()) audio_.SetVolume(ParseFloat(volume, 0.8f));
        } else if (asked == "1" || (asked != "0" && !scripted)) {
            SE_LOAD_SCOPE("audio: init");
            audio_.Init(AssetPath("sounds"));
            if (const std::string volume = Env("LOCO_VOLUME"); !volume.empty()) audio_.SetVolume(ParseFloat(volume, 0.8f));
        }
    }
    readyIn_ = std::chrono::duration<float>(std::chrono::steady_clock::now() - loadStarted_).count();
    se::LoadProfile::Report();
    PrintCacheStats("## load:");
    std::printf("## start: ready in %.2f s%c", readyIn_, 10);
    std::fflush(stdout);
#if LOCO_DEV_TOOLS
    {
        const bool        scripted = dev_.demo || !dev_.captureDir.empty() || !dev_.record.empty() || dev_.quitAt > 0.0f;
        const std::string wantSrv  = Env("LOCO_DEV_SERVER");
        if (wantSrv == "1" || (wantSrv != "0" && !scripted)) {
            const uint16_t port = static_cast<uint16_t>(std::clamp(static_cast<int>(ParseFloat(Env("LOCO_DEV_PORT"), 7890.0f)), 1024, 65535));
            devServer_          = std::make_unique<DevServer>();
            LiveEditRenderHooks hooks;
            hooks.syncInstance = [this](const std::string& guid) { render_.SyncSceneInstance(sim_, guid); };
            hooks.rebuildScene = [this]() { render_.RebuildScene(sim_); };
            hooks.rebuildBoxes = [this]() { render_.RebuildLevelGeometry(sim_); };
            hooks.rebuildFull  = [this]() { render_.RebuildFullLevel(sim_); };
            hooks.sceneStats   = [this]() {
                const auto& st = render_.SceneStats();
                Json        j  = Json::Object();
                j.Set("instances", Json(static_cast<double>(st.instances)));
                j.Set("drawn", Json(static_cast<double>(st.drawn)));
                j.Set("culledByDistance", Json(static_cast<double>(st.culledByDistance)));
                j.Set("culledByPortal", Json(static_cast<double>(st.culledByPortal)));
                j.Set("visibleRooms", Json(static_cast<double>(st.visibleRooms)));
                j.Set("activeRoom", Json(st.activeRoom));
                Json lods = Json::Array();
                for (int k = 0; k < 6; ++k) lods.Push(Json(static_cast<double>(st.lodCounts[k])));
                j.Set("lodCounts", std::move(lods));
                return j;
            };
            hooks.setPaused = [this](bool p) { state_.paused = p; };
            hooks.isPaused  = [this]() { return state_.paused; };
            hooks.quit      = []() { se::Application::Get().Close(); };
            hooks.applySky  = [this]() {
                render_.ApplyLevelSky(sim_.GetLevel(), true);
                render_.ApplySettings();
            };
            liveEdit_ = std::make_unique<MapLiveEdit>(sim_, std::move(hooks));
            liveEdit_->Mount(*devServer_);
            devServer_->ServeDirectory("/workbench", std::string(LOCO_SOURCE_DIR) + "/tools/workbench");
            std::string srvErr;
            if (devServer_->Start(port, "127.0.0.1", &srvErr)) {
                std::printf("## dev_server: listening on http://127.0.0.1:%u (MapLiveEdit + Workbench)\n", devServer_->Port());
                std::fflush(stdout);
            } else {
                std::printf("## dev_server: disabled (%s)\n", srvErr.c_str());
                std::fflush(stdout);
                liveEdit_.reset();
                devServer_.reset();
            }
        }
    }
#endif
    // LOCO_CHARACTER_MODEL=BodyKun.glb (or packs/bodykun/BodyKun.glb): the characters drawn with
    // another model on the set's skeleton, as the Animation panel's Character model picks one.
    if (const std::string want = Env("LOCO_CHARACTER_MODEL"); !want.empty()) {
        const auto  name  = std::filesystem::path(want).filename();
        std::string found;
        for (const std::string& path : sim_.CharacterModels())
            if (std::filesystem::path(path).filename() == name) found = path;
        if (!found.empty()) render_.SetCharacterModel(sim_, found);
        std::printf("## character model: %s\n", found.empty() ? ("not on this set's skeleton: " + want).c_str() : found.c_str());
    }
    ready_ = true;
    return true;
}

const char* GameLayer::LoadingWhat() const {
    if (loadStage_ < 0) return "";
    if (loadStage_ == 0) return "animations, level, people and cars";
    return loadStage_ - 1 < RenderWorld::kInitSteps ? RenderWorld::InitStepName(loadStage_ - 1) : "";
}

void GameLayer::OnDetach() {
    const auto closing = std::chrono::steady_clock::now();
    if (devServer_) devServer_->Stop();
    liveEdit_.reset();
    devServer_.reset();
    if (recorder_.IsOpen()) {
        int frames = recorder_.Frames();
        recorder_.Close();
        std::printf("## video: %d frames, %.1f s -> %s\n", frames, static_cast<float>(frames) / static_cast<float>(dev_.recordFps), dev_.record.c_str());
    }
    if (dev_.stats) PrintStats();
    if (ownImGui_) ownImGui_->OnDetach();
    ownImGui_.reset();
    ui_.reset();
    if (loading_.valid()) loading_.wait();  // (closed while still loading: the thread ends first)
    audio_.Shutdown();
    render_.Shutdown();
    if (trace_) std::fclose(trace_), trace_ = nullptr;
    sim_.Shutdown();
    se::Application::Get().SetActiveScene(nullptr);
    scene_.reset();
    se::Layer::OnDetach();
    std::printf("## exit: game closed in %.2f s%c", std::chrono::duration<float>(std::chrono::steady_clock::now() - closing).count(), 10);
    std::fflush(stdout);
}

// ------------------------------------------------------------------------------------------
PlayerControls GameLayer::ReadControls(float dt) {
    PlayerControls c;
    auto&          input = se::InputManager::Get();
    auto&          pad   = se::GamepadManager::Get();
    bool           ui    = ImGui::GetCurrentContext() && ImGui::GetIO().WantCaptureKeyboard && !state_.mouseCaptured;

    // Swimming: Space held swims up (tapped at the edge: climbs out), C or Ctrl held swims down.
    const bool swimming = sim_.Player().Swimming();
    if (swimming) crouchToggle_ = false;
    else if (Pressed(se::Key::C)) crouchToggle_ = !crouchToggle_;
    bool runHeld = false;
    if (!ui) {
        c.move.y = (keyDown_[se::Key::W] ? 1.0f : 0.0f) - (keyDown_[se::Key::S] ? 1.0f : 0.0f);
        c.move.x = (keyDown_[se::Key::D] ? 1.0f : 0.0f) - (keyDown_[se::Key::A] ? 1.0f : 0.0f);
        runHeld     = keyDown_[se::Key::LeftShift];
        c.jump      = Pressed(se::Key::Space);
        c.swimUp    = swimming && keyDown_[se::Key::Space];
        c.swimDown  = swimming && (keyDown_[se::Key::C] || keyDown_[se::Key::LeftControl]);
        c.interact  = Pressed(se::Key::E);
        c.drop      = Pressed(se::Key::G);
        c.cover     = Pressed(se::Key::Q);  // (throwing: the fire button, empty-handed)
        c.reload    = Pressed(se::Key::R);
        c.ragdoll   = Pressed(se::Key::K);
        if (!wheel_.open && wheel_.pick < 0) {  // with the wheel open the number keys pick from it
            if (Pressed(se::Key::D1)) c.equip = 1;
            if (Pressed(se::Key::D2)) c.equip = 2;
            if (Pressed(se::Key::D3) || Pressed(se::Key::X)) c.equip = 0;
        }
        // Cars: F gets in and out; at the wheel W/S are the pedals, A/D steer, Space is the handbrake.
        c.vehicle = Pressed(se::Key::F);
        if (sim_.Player().InVehicle()) {
            c.handbrake = keyDown_[se::Key::Space];
            c.jump      = false;
        }
    }
    if (state_.mouseCaptured) {
        glm::vec2 delta = glm::vec2(input.GetMouseDelta());
        c.lookYaw   = -delta.x * state_.mouseSensitivity;
        c.lookPitch = -delta.y * state_.mouseSensitivity;
        c.aim       = mouseDown_[se::Mouse::ButtonRight];
        c.fire      = mouseDown_[se::Mouse::ButtonLeft];
        // The test gun in hand: the mouse wheel steps through what it fires (down: the next).
        const float scroll = input.GetScrollDelta();
        if (scroll != 0.0f && sim_.Player().Equipped() != WeaponKind::None && sim_.Player().EquippedModel() == WeaponModel::PropGun) {
            const int n = static_cast<int>(PropLibrary::GunLoads().size());
            c.gunLoad   = (sim_.PropGunLoad() + (scroll < 0.0f ? 1 : -1) + n) % n;
        }
    }
    if (const se::GamepadId id = pad.GetFirstConnectedId(); id >= 0) {
        // The first pad there is, whichever slot it is in. GTA's layout.
        // A trigger's axis runs from -1 (let go) to 1: as 0..1, with a little slack at rest.
        const auto trigger = [&](se::GamepadAxis axis) { return glm::clamp(((pad.GetAxisRaw(id, axis) + 1.0f) * 0.5f - 0.06f) / 0.94f, 0.0f, 1.0f); };
        // The sticks as a whole, not axis by axis: a dead zone round the centre, so a diagonal
        // is as free as a straight push.
        const auto stick = [&](se::GamepadAxis x, se::GamepadAxis y) {
            const glm::vec2 v(pad.GetAxisRaw(id, x), pad.GetAxisRaw(id, y));
            const float     len = glm::length(v);
            return len < 0.16f ? glm::vec2(0.0f) : v / len * glm::min((len - 0.16f) / 0.80f, 1.0f);
        };
        const glm::vec2 left = stick(se::Gamepad::LeftX, se::Gamepad::LeftY), right = stick(se::Gamepad::RightX, se::Gamepad::RightY);
        const float     lt = trigger(se::Gamepad::LeftTrigger), rt = trigger(se::Gamepad::RightTrigger);
        c.move.x += left.x;
        c.move.y += -left.y;
        // Looking: slow near the centre for aiming, fast at the rim; slower still while aiming.
        const glm::vec2 look = right * glm::length(right) * (lt > 0.3f ? 0.55f : 1.0f);
        c.lookYaw   += -look.x * 3.4f * dt;
        c.lookPitch += -look.y * 2.2f * dt;
        c.aim  |= lt > 0.3f;
        c.fire |= rt > 0.3f;
        // Running: a click of the left stick, kept until the stick is let go.
        if (pad.IsButtonPressed(id, se::Gamepad::LeftThumb)) padRun_ = !padRun_;
        if (glm::length(left) < 0.05f) padRun_ = false;
        runHeld     |= padRun_;
        c.jump      |= pad.IsButtonPressed(id, se::Gamepad::A);
        c.interact  |= pad.IsButtonPressed(id, se::Gamepad::X);
        c.throwItem |= padThrow_;  // the left bumper, tapped (held: the weapon wheel)
        c.cover     |= pad.IsButtonPressed(id, se::Gamepad::RightBumper);
        c.drop      |= pad.IsButtonPressed(id, se::Gamepad::DPadDown);
        c.reload    |= pad.IsButtonPressed(id, se::Gamepad::DPadUp);
        c.vehicle   |= pad.IsButtonPressed(id, se::Gamepad::Y);
        if (swimming) {
            c.swimUp   |= pad.IsButtonDown(id, se::Gamepad::A);
            c.swimDown |= pad.IsButtonDown(id, se::Gamepad::B);
        } else if (pad.IsButtonPressed(id, se::Gamepad::B)) crouchToggle_ = !crouchToggle_;
        if (sim_.Player().InVehicle()) {
            c.throttle  = rt;
            c.brake     = lt;
            c.steer     = -left.x;
            c.handbrake = c.handbrake || pad.IsButtonDown(id, se::Gamepad::A);
            c.aim = c.fire = c.jump = false;
        } else if (pad.IsButtonPressed(id, se::Gamepad::DPadRight)) {
            // Cycle: holster -> pistol -> rifle.
            WeaponKind k = sim_.Player().Equipped();
            c.equip      = k == WeaponKind::None ? 1 : k == WeaponKind::Pistol ? 2 : 0;
        } else if (pad.IsButtonPressed(id, se::Gamepad::DPadLeft)) {
            c.equip = 0;
        }
    }
    padThrow_ = false;
    if (wheel_.open) {
        // The mouse (or the right stick) is the wheel's: the camera holds still and nothing is fired.
        c.lookYaw = c.lookPitch = 0.0f;
        c.aim = c.fire = false;
        c.gunLoad = -1;
    }
    c.pickWeapon = wheel_.pick;
    wheel_.pick  = -1;
    if (glm::length(c.move) > 1.0f) c.move = glm::normalize(c.move);
    c.crouch = crouchToggle_;
    // Walking by default; the run button sprints, and a jog stays after it until the player stops.
    gait_.Update(c, runHeld, dt);
    return c;
}

// A scripted tour for unattended runs: every phase exercises one feature in front of the camera.
PlayerControls GameLayer::DemoControls(float t) {
    PlayerControls c;
    static int     phase = -1;
    struct Step {
        float       until;
        const char* marker;
    };
    const Step steps[] = {{6.0f, "track"}, {11.0f, "slope20"}, {16.0f, "stairs"}, {21.0f, "rough"}, {30.0f, "pickup"}, {44.0f, "range"}, {1e9f, "pile"}};
    int        now     = 0;
    while (t >= steps[now].until) ++now;
    float t0 = now == 0 ? 0.0f : steps[now - 1].until;
    float lt = t - t0;
    if (now != phase) {
        phase = now;
        sim_.TeleportPlayerTo(steps[now].marker);
        crouchToggle_ = false;
    }
    auto edge = [&](float at) { return lt >= at && lt < at + 1.0f / 30.0f; };
    switch (now) {
        case 0:  // gaits
            c.move.y = 1.0f;
            c.walk   = lt < 1.5f;
            c.sprint = lt > 3.5f;
            break;
        case 1:
        case 2:
        case 3: c.move.y = 1.0f; break;
        case 4:  // pick things up: pistol from the table, then an item from the floor
            if (lt < 0.8f) c.move.y = 1.0f;
            c.interact = edge(1.2f) || edge(3.0f) || edge(5.0f) || edge(7.0f);
            if (lt > 2.0f && lt < 2.6f) c.move.x = -1.0f;
            if (lt > 4.0f && lt < 4.7f) c.move.x = 1.0f;
            break;
        case 5:  // shoot: standing, strafing, crouched
            c.aim  = lt > 0.8f;
            c.fire = lt > 1.6f && std::fmod(lt, 0.5f) < 0.1f;
            if (lt > 5.0f && lt < 8.0f) c.move.x = std::sin(lt * 2.0f);
            crouchToggle_ = lt > 9.0f;
            break;
        default:
            c.move.y = lt < 1.2f ? 1.0f : 0.0f;
            c.lookYaw = Radians(25.0f) / 60.0f;
            break;
    }
    c.crouch = crouchToggle_;
    return c;
}

// One pose after another at the spawn point, for inspection captures.
PlayerControls GameLayer::ShowcaseControls(float t) {
    PlayerControls c;
    static int     stage = 0;
    Character&     p     = sim_.Player();
    auto spawn = [&](const PropDef& def, float height) {
        int idx = sim_.AddProp(def, {p.Position() + p.Forward() * 0.55f + kUp * height, kQuatIdentity});
        sim_.Physics().SetKinematic(sim_.Props()[idx].body, true);
    };
    auto at = [&](int index, float time) {
        if (stage == index && t >= time) {
            ++stage;
            return true;
        }
        return false;
    };
    if (at(0, 0.6f)) spawn(PropLibrary::Pistol(), 0.9f);
    if (at(1, 0.8f)) c.interact = true;
    if (t > 2.6f && t < 5.2f) c.aim = true;                       // pistol aim: capture at 4.0
    if (at(2, 5.4f)) spawn(PropLibrary::Rifle(), 0.9f);
    if (at(3, 5.6f)) c.interact = true;
    if (at(4, 7.2f)) c.equip = 2;
    if (t > 7.8f && t < 10.2f) c.aim = true;                      // rifle aim: capture at 9.2
    if (at(5, 10.4f)) c.equip = 0;
    if (at(6, 11.0f)) spawn(PropLibrary::Crate(), 0.2f);
    if (at(7, 11.2f)) c.interact = true;
    if (t > 13.0f && t < 15.0f) c.move.y = 1.0f;                  // carrying: capture at 14.2
    if (at(8, 15.2f)) c.drop = true;
    crouchToggle_ = t > 16.0f && t < 18.6f;                        // crouch walk: capture at 17.6
    if (t > 16.6f && t < 18.6f) c.move.y = 1.0f;
    if (at(9, 19.2f)) c.ragdoll = true;                           // ragdoll: capture at 20.4, up again by ~25
    c.crouch = crouchToggle_;
    return c;
}

// ------------------------------------------------------------------------------------------
// Tour (LOCO_DEMO=4): every variant in front of the camera, one captioned segment after another,
// each from a fresh level. Made to be recorded (LOCO_RECORD), so that the motion can be judged
// by eye without anybody at the keyboard.
// ------------------------------------------------------------------------------------------
// The point the shooting lab's segments (87 to 90) turn the player's aim to, for the log to say how
// far each of the player's rounds passed from it.
static glm::vec3 gTourAim{0.0f};
static bool      gTourAiming = false;
static int       gTourShots  = 0;  // the player's rounds seen while the lab's segments aim

PlayerControls GameLayer::TourControls(float t) {
    struct Segment {
        float       length;
        const char* camera;  // "" = the game's own third-person camera
        const char* caption;
    };
    static const Segment kSegments[] = {
        {12.0f, "front34", "Andar, trote, corrida e parar"},
        {11.5f, "side", "Agachar e pulo"},
        {22.0f, "front34", "Pistola: pegar, guardar, sacar, mirar andando em todas as direções, atirar"},
        {9.5f, "side", "Parede: a arma recolhe e não atira"},
        {21.0f, "front34", "Rifle: mirar andando em todas as direções, atirar, correr, agachar"},
        {12.5f, "front34", "Lata numa mão, pistola na outra: mirar, atirar, agachar"},
        {10.0f, "front34", "Caixote com as duas mãos e arremesso"},
        {13.0f, "", "Tiros em NPCs: reação física e ragdoll"},
        {8.0f, "front34", "Ragdoll do jogador e levantar"},
        // Cars (segments 9 and on)
        {19.0f, "", "Carro: ir até a porta, abrir, entrar, fechar, dirigir, parar, sair e fechar"},
        {15.0f, "", "Esportivo: arrancada, curvas e freio de mão"},
        {13.0f, "", "Picape: pesada e alta, inclina nas curvas"},
        {9.5f, "look:146.5,2.0,173.5,140.5,0.8,178.2", "Batida de frente na parede: lataria, capô, vidros"},
        {9.5f, "", "Batida na lateral de outro carro"},
        {9.0f, "look:212,2.2,70,200,1.6,60", "Rampa: voo e pouso na suspensão"},
        {13.0f, "", "Tirar o motorista de dentro do carro"},
        {8.0f, "look:86,2.0,22,80,1.0,30", "Atropelamento"},
        {9.0f, "", "Pular do carro em movimento"},
        // The active body (segments 18 and on)
        {13.0f, "front34", "Empurrões: o corpo ativo se equilibra e dá passos"},
        {14.0f, "front34", "Empurrões fortes: cai com os braços à frente e levanta"},
        {7.0f, "side", "Queda de 1 m: a animação aterrissa"},
        {9.0f, "side", "Queda de 2,5 m: o corpo assume no ar e aterrissa"},
        {10.0f, "side", "Queda de 5 m: braços girando, impacto, machucado"},
        {9.0f, "side", "Queda de 10 m: fatal"},
        {8.0f, "side", "Morto correndo: o embalo leva o corpo"},
        {30.0f, "front34", "Objetos lançados"},
        {19.0f, "front34", "Tiros"},
        // Getting over things (segment 27)
        {41.0f, "", "Subir nas coisas: 1 m correndo, 1,5 e 2,5 m, muro, ângulo, dois degraus, tiro no meio"},
        // Weapons on the move (segment 28)
        {28.5f, "front34", "Armas andando: ombros e braços acompanham o passo"},
        // The same unaimed (segment 29)
        {31.5f, "front34", "Arma sem mirar: parado, andando, parando, correndo"},
        // Hands close up, the trigger and the shot (segment 30)
        {27.0f, "front34", "Mãos na arma, gatilho e tiro"},
        // Aiming over walls (segment 31) and the climb edges station (segment 32)
        {33.0f, "", "Mirar por cima de muros: 1 m e 1,4 m, agachado atrás de 1,2 m (levanta), rifle em 1,4 m, 1,8 m (posição alta)"},
        {31.0f, "", "Quinas marcadas: pirâmide de degraus, muro de 1,4 m, viga, contêiner de 2,6 m, bloco de 3,4 m (não sobe)"},
        // The two places behind the pads (segments 33 and 34)
        {34.0f, "", "Apartamento de dia: pad, corredor, subir na ilha da cozinha, pistola na sala, vidro da sacada, pad de volta"},
        {29.0f, "", "Pátio à noite, visão noturna: pad, cano agachado, sem visão (N), subir no contêiner, entrar no contêiner aberto"},
        // Things to work with the interact key (segment 35)
        {27.0f, "", "Itens: abrir a geladeira, fazer café, pegar a caneca e beber, pôr a bolsa, guardar espólio"},
        // The city (segments 36 to 38): they need LOCO_LEVEL=city.
        {13.0f, "", "Cidade: lança-granadas na fachada e num carro estacionado"},
        {30.0f, "", "Cidade: uma volta de carro no quarteirão"},
        {9.0f, "look:55.5,2.6,-6.0,67.0,1.0,2.4", "Cidade: batida na fachada"},
        // The police yard (segments 39 to 41): they need LOCO_LEVEL=police.
        // (The camera goes with one officer at a time, a few metres off: see the cases below.)
        {42.0f, "", "Polícia: o jogador foge (sem tiros, para ver a manobra). Em cima de cada um: papel | o que faz"},
        {34.0f, "", "Polícia, por cima do ombro de quem persegue o jogador que foge, agora atirando"},
        {38.0f, "", "Polícia: o jogador some no quarto dos fundos; a câmera segue quem vai procurar e entra na casa"},
        {30.0f, "", "Polícia, de frente: agachado atrás da cobertura, levanta, atira, abaixa"},
        // (43 and 44: the same yard.)
        {58.0f, "", "Polícia: o jogador foge de carro; os mais próximos dos carros pegam um e vão atrás; ele para e desce, eles também"},
        {40.0f, "", "Polícia: granada no meio deles (correm); depois, com medo, atiram por cima da cobertura sem olhar"},
        {40.0f, "", "Polícia reage ao jogador: arma apontada para um deles (aos 6 s), depois corrida para cima de outro (aos 18 s). Perfil | papel | o que faz | humor"},
        // Putting the weapons away and drawing them on the move (segment 46)
        {35.0f, "back34", "Guardar e sacar: rifle nas costas e pistola no coldre, parado, andando, trotando, agachado e com a camera girando"},
        // The long gun on its sling (segment 47)
        {44.0f, "back34", "Fuzil na bandoleira: balanca com o corpo, e cai com ele"},
        // Firing from the hip, the left button only (segment 48); sharp changes of direction (segment 49)
        {24.0f, "front34", "Tiro do quadril, so o botao esquerdo (sem mirar): pistola e rifle"},
        {30.0f, "", "Mudanca brusca de direcao: 180 e 90 graus andando, trotando e correndo"},
        // The rifle on its sling and the pistol in its holster through everything brusque (segment 50)
        {62.0f, "back34", "Fuzil nas costas e pistola no coldre: arrancadas, viradas, desvios, pulos e quedas"},
        // Picking things up (segment 51)
        {36.0f, "side", "Pegar itens"},
        // The active body's rules (segments 52 to 58): each as its check in tests/ScenariosBodyRules.cpp does it
        {9.0f, "front34", "Corpo: solto carregando o caixote (bracos partem da pose, nao do idle)"},
        {9.0f, "side", "Corpo: caixote no caminho do passo (o pe nao sobe nem chuta)"},
        {9.0f, "side", "Corpo: um pe deixado a frente por um passo, depois ajeita a postura"},
        {9.0f, "front34", "Corpo: empurrao forte de lado (as pernas cedem uma depois da outra)"},
        {9.0f, "side", "Corpo: cai sobre uma caixa alta (larga o equilibrio)"},
        {15.0f, "side", "Corpo: derrubado, caixote ao lado, levanta sem empurrar o caixote"},
        {7.0f, "front34", "Corpo: passo largo demais para a perna (o pe desce mais curto, nao fica no ar)"},
        // Turning on the move (segment 59): the capsule goes where the stick says (turn_on_the_move)
        {26.0f, "side", "Viradas: a capsula segue o stick; meia-volta com clip, 90 graus sem clip"},
        // The same with motion matching, drawn (segment 60; match_on_the_move)
        {26.0f, "side", "Motion matching: ciano = para onde a capsula vai, laranja = o frame que toca"},
        // Motion matching played as a player plays (segments 61 and 62; match_player)
        {30.0f, "", "Motion matching: correndo em circulo com a camera girando (o passo curva, sem clip de virada)"},
        {31.0f, "", "Motion matching: A e D martelados, W+A / W+D trocados (cada virada vai ate o fim)"},
        // Aiming and strafing as a player does (segments 63 and 64; aim_player): the legs
        {29.0f, "front34", "Rifle mirando e andando de lado (blend): as pernas"},
        {29.0f, "front34", "Rifle mirando e andando de lado (motion matching): as pernas"},
        // Getting up as it lies (segment 65; body_gets_up_as_it_lies)
        {17.0f, "side", "Corpo: derrubado de costas, depois de brucos: levanta como caiu e fica de pe sem saltar"},
        // The squad's orders (segments 66 and 67; police_falls_back, police_stand_off): LOCO_LEVEL=police
        {40.0f, "", "Policia: dois caem juntos aos 8 s (um terco do esquadrao): ordem de recuar, todos ficam longe"},
        {50.0f, "", "Policia: impasse atras do muro de 1,4 m; 10 s sem visada limpa: metade dos tiros; 6 s depois um terco cobre e o resto entra pelos lados"},
        // Going round the player's line of fire (segment 68; police_flanks): LOCO_LEVEL=police
        {40.0f, "", "Policia: caminho azul contorna a linha de tiro do jogador (cinza: o mais curto); circulo vermelho: onde um policial se feriu no caminho, os outros desviam"},
        // Searching in file (segment 69; police_file): LOCO_LEVEL=police
        {34.0f, "", "Policia em fila: o jogador some no quarto dos fundos; o lider para na esquina cega, agacha e varre com a arma; os outros pisam onde ele pisou"},
        // The first look of a search, fanned out the way they were going (segment 70; police_fan): LOCO_LEVEL=police
        {40.0f, "", "Policia em leque: o jogador foge correndo para oeste e some; onde o perderam, os lideres se abrem em leque na direcao da fuga (linhas laranja, a partir do X vermelho atras); o raio da busca encolhe"},
        // The sweep's middle drifting the way the player really is (segment 71; police_drift): LOCO_LEVEL=police
        {44.0f, "", "Policia: o jogador some atras do muro norte; o meio da busca (ponto cinza) anda devagar, 0,8 m/s, para onde ele esta de verdade, e os policiais procuram cada vez mais perto"},
        // Staggering (segment 72; body_stagger): a shove past what the matrix gives
        {36.0f, "side", "Corpo: cambaleio. Empurrao forte: passos cada vez mais longos, pernas cansam, bracos a frente, cai. Depois o mesmo sem cambaleio, e um pela frente (bracos giram)"},
        // Catching a fall on the hands (segment 73; body_catch_fall)
        {28.0f, "side", "Corpo: maos aparam a queda. Bracos quase retos ao tocar, palma no chao, braco cede aos poucos. Depois os bracos de antes (dobrados, cedem de uma vez), e uma queda sobre um caixote"},
        // Covering a blow with an elbow (segment 74; body_hit_flex)
        {26.0f, "front34", "Corpo: golpe no tronco, o cotovelo daquele lado dobra na frente do peito; golpe no braco, o outro braco sobe ate o rosto. Depois o mesmo sem cobrir, e um empurrao forte por tras (bracos abrem)"},
        // Landing a drop standing still (segment 75; body_drop_landing)
        {33.0f, "side", "Corpo: queda parado de 2, 3 e 3,5 m: as pernas freiam agachando, tronco sobre os joelhos, levanta. 5 m: as pernas freiam, cedem, maos no chao"},
        // The archipelago from the air (segment 76): LOCO_LEVEL=islands. The camera flies the map's
        // own path (IslandMap::flight): over the reef, along the long bridge, low over a mangrove
        // islet, into the cove, over the forest, up to the whole of it.
        {72.0f, "look:0,300,0,0,0,1", "Ilhas: voo sobre o arquipelago (recife, ponte longa, mangue, enseada, mata, vista do alto)"},
        // The water lab (segments 77 and 78): LOCO_LEVEL=water. On foot: into the sea from the beach,
        // treading water, off the tower, things thrown in from the pier; then a car off the quay.
        {47.0f, "side", "Agua: entrar no mar (mais fundo, mais lento), boiar onde nao da pe, pular da torre de 6,6 m, coisas jogadas do pier"},
        {75.0f, "look:12,5,47,25,0,40", "Agua: carro cai do cais. Boia no ar da cabine, cofre aberto puxa o bico, cabine enche pelas frestas, afunda de bico"},
        // Under the water (segment 79, LOCO_LEVEL=water): the camera goes down into it.
        {44.0f, "look:-3.5,-2.6,6,0,-0.3,10", "Agua: debaixo d'agua (o vermelho some primeiro, a superficie vista de baixo, raios de sol, coisas jogadas do pier, o poco de 40 m)"},
        // Foam and ripples (segment 80, LOCO_LEVEL=water): things thrown in, wading, rounds into it, the shore.
        {43.0f, "look:11.5,2.6,24.5,15.5,0,29.5", "Agua: espuma e ondulacao (cratera, anel, espuma que estoura; esteira de quem anda; tiros; a beira)"},
        // Real waves (segment 81, LOCO_LEVEL=water): the wind's sea, a floater on it, the surf, the
        // swash up the sand.
        {52.0f, "look:0,6,47,0,0,90", "Agua: ondas de verdade (vento 7 m/s): 32 ondas espalhadas em volta do vento, caixote subindo e descendo, no raso a onda freia, vira para a praia, cresce e arrebenta, a agua sobe a areia e volta"},
        // The forest (segment 82, LOCO_LEVEL=forest): the trail walked from the south wall to the
        // crest, through the puddle at the bend, a turn all the way round in the clearing, the valley.
        {60.0f, "", "Floresta: a trilha do muro ate a crista"},
        // The forest's ground cover (segment 83, LOCO_LEVEL=forest): through the clearing's grass
        // off the trail, a slow turn round near the ground, across the trail into the grass again.
        {30.0f, "", "Floresta: a grama da clareira (touceiras finas de longe, cheias de perto)"},
        // How the water answers what goes into it (segment 84, LOCO_LEVEL=water): someone dropping in,
        // a crate, a jog knee deep, rounds, a car flat from 2 m; close up, with the numbers.
        {50.0f, "look:-9.5,1.4,12.5,-6,0.6,16", "Agua: reacoes (spray, jato, trem de aneis, onda de proa, espuma) medidas contra agua de verdade"},
        // The test gun (segment 85; prop_gun): each load in turn, as the mouse wheel picks it, then a
        // barrel at the one down the range.
        {29.0f, "", "Lança-objetos: a roda do mouse troca o projétil; sai reto pela mira, a parábola vem da inclinação da arma"},
        // Each weapon model in the hand, aimed and fired (segment 86; weapon_grips). LOCO_TOUR_WEAPON=<id>: that one alone.
        {80.0f, "grip", "Armas"},
        // The shooting lab (segments 87 to 90): LOCO_LEVEL=range. What a round goes through (87;
        // shots_through), what breaks where it is struck (88; shots_break), the trail along a
        // round's whole way (89; shots_trails), holes that stay drawn however many (90; shots_marks).
        {36.0f, "look:-4.5,2.6,2,0,1.2,8", "Tiros atravessam: tabuas, vidro, tabua de lado, oito tabuas, um carro"},
        {30.0f, "look:19.5,2.2,2.5,25.5,1.1,7", "Quebra onde acerta: vidro duas vezes, tabua presa nas pontas, compensado"},
        {22.0f, "look:56.5,2.1,3.5,60,1.5,30", "Rastro do tiro: da boca do cano ate onde parou, some aos poucos"},
        {30.0f, "", "Marcas: 600 furos na parede; a camera gira e anda, os furos na tela ficam"},
        {24.0f, "", "Bolsa pesada (duffel): pegar no banco, nas costas parado, andando, trotando, correndo, tirar"},
        {52.0f, "", "Carros novos: seda, cupe, SUV grande, picape grande. Ir ate a porta, abrir, entrar, fechar, sair"},
        // Cover (segment 93; cover_ scenarios): the cover row, a high wall with the rifle, a low one
        // (up over it, blind, over it), then the pistol at another high one.
        {39.0f, "", "Cobertura (Q)"},
        // Every bag of the bag pack (segment 94; bags_all): on the night yard's workbench, each put
        // on, seen from behind and put down.
        {57.0f, "", "Todas as bolsas: as 12 na bancada do galpao; cada uma vestida e tirada"},
        // Cover's shoulder (segment 95; cover_shoulder): aimed out of each end of a high wall, the
        // camera over the shoulder on that end's side; off the wall, back over the right one.
        {17.0f, "", "Cobertura: a camera vai para o ombro do lado aberto"},
        // The camera held by hand (segment 96; camera_motion): standing, walking, running,
        // sprinting, aiming, a drop; then the same run with it off (LOCO_CAMERA_MOTION=0).
        {30.0f, "", "Camera na mao: parado, andando, correndo, sprint, mirando, queda; depois desligada"},
        // The terrain made in Blender (segment 97; LOCO_LEVEL=scene:maps/terrain_demo/scene.json,
        // scene_terrain_demo): the path walked between hills, a turn round, then into a tree.
        {50.0f, "", "Terreno do Blender: relevo, camadas pintadas, vegetacao pintada (arvores e pedras com colisao)"},
        // Footsteps by ground (segment 98; same map, sound_ground): each painted layer walked to in
        // turn; the caption says what the feet are on and the steps on each.
        {90.0f, "", "Passos por superficie: cada camada pintada do terreno, o som do passo muda com o chao"},
        // Ground without repeats (segment 99; same map): hex tiling, a camera going round low over
        // the painted layers and far over the grass, where a tiled picture shows its grid.
        {30.0f, "orbit:-6,0,4,16,2.5,9,0,0.6", "Chao sem repeticao: cada textura em hexagonos girados ao acaso, nada se repete nem de perto nem longe"},
        // Footsteps on every ground (segment 100; LOCO_LEVEL=scene:maps/ground_sounds/scene.json,
        // sound_ground_level): a patch for each ground role, the kits from the user's pack among
        // them, walked in turn; the caption says the patch, what the feet are on and the steps.
        {240.0f, "", "Sons de chao: cada chao do jogo, um depois do outro, o passo muda com o chao"},
        // The light that comes back from the city round (segment 101; LOCO_LEVEL=city, light_world):
        // the shop fronts under their awnings, the world volume on and off every 3 s.
        {27.0f, "look:-3.2,1.7,21.0,-7.6,1.4,2.0", "Luz indireta da cidade (volume do mundo, tijolos finos onde precisa)"},
        // The torch (segment 102; LOCO_LEVEL=gi, torch_*, render checks torch and torch_gi): in the
        // lab's tunnel, then in its colour room, the beam swept slowly; the light it sends on off
        // what it lights on and off every 4 s.
        {32.0f, "", "Lanterna (L): feixe com sombra, a luz que ele acende rebate nas superficies (tunel, sala de cores)"},
        // Swimming (segment 103; LOCO_LEVEL=scene:maps/test/scene.json, swim_*): off the pool's wall
        // into the water, treading it, the strokes on top, a dive, along under it, up again, and out
        // over the wall.
        {30.0f, "", "Natacao: boiar, nadar, mergulhar (C), nadar submerso para onde a camera olha, subir (Espaco), sair pela borda"},
        // Cluster geometry (segment 104; LOCO_LEVEL=clusters, render checks cluster_lod): the camera
        // low through the lab's field of rocks and logs, then up over it; from 24 s the error a
        // cluster may show goes from 1 pixel to 16 and back every 3 s, so what the choice does shows.
        {36.0f, "", "Geometria em clusters: detalhe escolhido por cluster na GPU, erro abaixo de 1 pixel"},
        // Every static mesh as cluster geometry (segment 105; the test level, se::AutoClusters,
        // loco_tests autoclusters, render checks auto_clusters): the gym from its spawn drawn back
        // to 60 m, then the apartment's living room (lightmapped); the debug view (F9) in turn:
        // off, triangles, clusters, groups, levels, 3.6 s each.
        {36.0f, "", "Clusters automaticos: toda malha estatica da cena de teste vira geometria em clusters"},
        // A crowd as cluster geometry (segment 106; LOCO_LEVEL=crowd, LOCO_CROWD figures,
        // loco_tests autoclusters, render checks skinned_clusters): along its first row, then up
        // over all of it; from 24 s the debug view (F9) in turn, 2.4 s each.
        {36.0f, "", "Multidao em clusters: cada figurante posado pelos ossos dentro da busca de vertices, poses de um banco"},
    };
    const int      last = std::min(dev_.tourTo, static_cast<int>(sizeof(kSegments) / sizeof(kSegments[0])) - 1);
    PlayerControls c;
    int            index = std::max(dev_.tourFrom, 0);
    float          start = 0.0f;
    while (index <= last && t >= start + kSegments[index].length) start += kSegments[index++].length;
    if (index > last) {
        se::Application::Get().Close();
        return c;
    }
    const float lt = t - start;
    Character*  p  = &sim_.Player();
    if (index != tourSegment_) {
        tourSegment_ = index;
        tourPrev_    = -1.0f;
        tourPick_    = -1;
        tourHeldAt_  = -1;
        sim_.Reset();
        render_.Rebuild(sim_);
        p                    = &sim_.Player();
        crouchToggle_        = false;
        dev_.camera          = kSegments[index].camera;
        // LOCO_TOUR_CAMERA: the segment seen from somewhere else (to look at one thing in it closely).
        if (static const std::string other = Env("LOCO_TOUR_CAMERA"); !other.empty()) dev_.camera = other;
        caption_             = kSegments[index].caption;
        shoveUntil_          = -1.0f;
        arrowUntil_          = -1.0f;
        state_.draw.feet     = false;  // a clean picture: only the aim line stays
        state_.draw.velocity = false;
        // The shooting lab: no red aim line on the shot's path (the trail is what is looked at).
        state_.draw.aim      = !(index >= 87 && index <= 90);
        // Motion matching: played all along (LOCO_MM=0: the blend), drawn in its own segments (or
        // all along, LOCO_MM_DEBUG).
        state_.draw.motionMatch  = (index >= 60 && index <= 62) || index == 64 || Env("LOCO_MM_DEBUG") == "1";
        p->tuning.motionMatching = Env("LOCO_MM") != "0";
        if (index == 0 || index == 1 || index == 28 || index == 29 || index == 30 || index == 46 || index == 47 || index == 48 || index == 49 || index == 50 || index == 59 ||
            index == 60 || index == 61 || index == 62 || index == 63 || index == 64 || index == 86)
            sim_.TeleportPlayerTo("track");
        auto seat = [&](const char* car, const char* marker) {
            if (const auto* m = sim_.GetLevel().FindMarker(marker)) sim_.PutPlayerInCar(car, m->pos, m->yaw);
        };
        if (index == 9) sim_.TeleportPlayer({kProvingGroundX + 6.5f, 0.0f, -10.5f}, Radians(60.0f));
        if (index == 93) sim_.GiveWeapon(*p, WeaponModel::Rifle, true);
        if (index == 10) seat("sports", "strip");
        if (index == 11) seat("pickup", "skidpad");
        if (index == 12) seat("hatchback", "crashwall");
        if (index == 13) seat("pickup", "tbone");
        if (index == 14) seat("sports", "jump");
        if (index == 15) {
            if (const auto* m = sim_.GetLevel().FindMarker("carjack")) sim_.TeleportPlayer(m->pos + glm::vec3(-3.0f, 0.0f, -8.0f), 0.0f);
        }
        if (index == 16) seat("pickup", "crossing");
        if (index == 17) seat("hatchback", "strip");
        if (index == 18 || index == 19 || index == 25 || index == 26 || (index >= 52 && index <= 58) || index == 65 || index == 72 || index == 73 || index == 74 || index == 75) sim_.TeleportPlayerTo("shove");
        static const char* kDrops[] = {"drop1", "drop2_5", "drop5", "drop10"};
        if (index >= 20 && index <= 23) sim_.TeleportPlayerTo(kDrops[index - 20]);
        if (index == 24) sim_.TeleportPlayerTo("track");
        if (((index >= 77 && index <= 81) || index == 84) && (!sim_.GetWater() || sim_.GetWater()->Volumes().empty() || !sim_.GetLevel().FindMarker("agua_praia"))) {
            std::printf("## tour: segments 77 to 80 are the water lab's: run with LOCO_LEVEL=water\n");
            se::Application::Get().Close();
            return c;
        }
        if (index == 77) sim_.TeleportPlayerTo("agua_praia");
        if (index == 78) seat("hatchback", "agua_cais_carro");
        if (index == 79) sim_.TeleportPlayerTo("agua_fundo");
        if (index == 80) sim_.TeleportPlayerTo("agua_pier");
        if (index == 81) sim_.TeleportPlayerTo("agua_praia");
        if ((index == 82 || index == 83) && !sim_.GetLevel().FindMarker("floresta_saida")) {
            std::printf("## tour: segments 82 and 83 are the forest's: run with LOCO_LEVEL=forest%c", 10);
            se::Application::Get().Close();
            return c;
        }
        if (index == 83 && !sim_.GetLevel().fields.empty())
            sim_.TeleportPlayer({-5.0f, sim_.GetLevel().fields[0].Height(-5.0f, 6.0f) + 0.05f, 6.0f}, 0.6f);
        if (index >= 97 && index <= 99 && !(sim_.GetLevel().scene && sim_.GetLevel().scene->name == "terrain_demo")) {
            std::printf("## tour: segments 97 to 99 are the terrain demo's: run with LOCO_LEVEL=scene:maps/terrain_demo/scene.json%c", 10);
            se::Application::Get().Close();
            return c;
        }
        if (index == 100 && !(sim_.GetLevel().scene && sim_.GetLevel().scene->name == "ground_sounds")) {
            std::printf("## tour: segment 100 is the ground sounds level's: run with LOCO_LEVEL=scene:maps/ground_sounds/scene.json%c", 10);
            se::Application::Get().Close();
            return c;
        }
        if (index == 103 && !(sim_.WaterDepth({-15.0f, 2.0f, 4.0f}) > 1.0f)) {
            std::printf("## tour: segment 103 is the pool's: run with LOCO_LEVEL=scene:maps/test/scene.json%c", 10);
            se::Application::Get().Close();
            return c;
        }
        if (index == 106 && !sim_.GetLevel().FindMarker("crowd_back")) {
            std::printf("## tour: segment 106 is the crowd lab's: run with LOCO_LEVEL=crowd\n");
            se::Application::Get().Close();
            return c;
        }
        if (index == 105 && sim_.GetLevel().FindMarker("clusters_field")) {
            std::printf("## tour: segment 105 is the test level's: run without LOCO_LEVEL\n");
            se::Application::Get().Close();
            return c;
        }
        if (index == 104 && !sim_.GetLevel().FindMarker("clusters_field")) {
            std::printf("## tour: segment 104 is the cluster lab's: run with LOCO_LEVEL=clusters\n");
            se::Application::Get().Close();
            return c;
        }
        if (index == 102 && !sim_.GetLevel().FindMarker("gi_tunnel_in")) {
            std::printf("## tour: segment 102 is the torch lab's: run with LOCO_LEVEL=gi\n");
            se::Application::Get().Close();
            return c;
        }
        if (index >= 87 && index <= 90 && !sim_.GetLevel().FindMarker("range_boards")) {
            std::printf("## tour: segments 87 to 90 are the shooting lab's: run with LOCO_LEVEL=range\n");
            se::Application::Get().Close();
            return c;
        }
        if (index == 76 && !sim_.GetLevel().islands) {
            std::printf("## tour: segment 76 is the archipelago's: run with LOCO_LEVEL=islands\n");
            se::Application::Get().Close();
            return c;
        }
        if (index >= 36 && index <= 38 && !sim_.GetLevel().finished) {
            std::printf("## tour: segments 36 to 38 are the city's: run with LOCO_LEVEL=city\n");
            se::Application::Get().Close();
            return c;
        }
        if (((index >= 39 && index <= 45) || (index >= 66 && index <= 71)) && !sim_.Police()) {
            std::printf("## tour: segments 39 to 42 are the police yard's: run with LOCO_LEVEL=police\n");
            se::Application::Get().Close();
            return c;
        }
        if ((index >= 39 && index <= 45) || (index >= 66 && index <= 71)) p->tuning.god = true;
        // Behind the 1.4 m wall in the middle of the yard: the head over it, the chest behind (police_stand_off).
        // (The push after six seconds of stand-off, as the test has it: given fifteen, the squad's own flanking ends it first.)
        if (index == 67) {
            sim_.TeleportPlayer({-18.25f, 0.0f, -16.55f}, 0.0f);
            if (sim_.Police()) sim_.Police()->tuning.lullFor = 6.0f;
        }
        if (index == 43 && sim_.Police()) {
            glm::vec3 open;
            if (sim_.Police()->CarNav().Nearest(p->Position(), open, 12.0f)) sim_.PutPlayerInCar("sports", open, 0.0f);
            p = &sim_.Player();
        }
        dev_.showPolice = dev_.showPoliceAsked || (index >= 39 && index <= 45) || (index >= 66 && index <= 71);
        if (index == 36) sim_.TeleportPlayerTo("city_shoot");
        if (index == 101) sim_.TeleportPlayerTo("spawn");
        if (index == 37) seat("sports", "city_drive");
        if (index == 38) seat("hatchback", "city_crash");
        tourLap_ = 0;
        p = &sim_.Player();
    }
    Car* car = sim_.PlayerCar();
    auto pedals = [&](float forward, float steer = 0.0f, bool handbrake = false) {
        c.throttle  = std::max(forward, 0.0f);
        c.brake     = std::max(-forward, 0.0f);
        c.steer     = steer;
        c.handbrake = handbrake;
    };
    float carSpeed = car ? car->vehicle.Telemetry().speed : 0.0f;
    auto at = [&](float mark) { return tourPrev_ < mark && lt >= mark; };
    // A shove is shown for a moment: a thick arrow from where it comes to the chest it lands on
    // (longer for a harder one), and a line added to the caption.
    // What is flying at the player is named under the caption for a moment. A shot cannot be seen:
    // an arrow shows its line for as long.
    render_.ShowArrow(shoveFrom_, shoveTo_, t < arrowUntil_);
    caption_ = std::string(kSegments[index].caption) + (t < shoveUntil_ ? "   |   " + shoveText_ : std::string());
    if (index == 76 && sim_.GetLevel().islands) {
        // The fly-over: the camera on the map's path; under the caption, where it is and what the
        // ground and plants cost this frame.
        const IslandMap& map = *sim_.GetLevel().islands;
        const CameraKey  k   = map.FlightAt(lt);
        char             cam[200];
        std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", k.eye.x, k.eye.y, k.eye.z, k.target.x, k.target.y, k.target.z);
        dev_.camera = cam;
        const IslandInfo* where = nullptr;
        float             best  = 900.0f;
        for (const IslandInfo& i : map.islands) {
            const float d = glm::length(i.c - glm::vec2(k.target.x, k.target.z));
            if (d < best && i.name.rfind("Ilhota", 0) != 0 && i.name.rfind("Coroa", 0) != 0) best = d, where = &i;
        }
        if (const IslandsRender* ir = render_.Islands()) {
            const auto& st = ir->GetStats();
            char        line[220];
            std::snprintf(line, sizeof line, "   |   %s%salt %.0f m, chao %d + plantas %d malhas, %.1f M tri, %d na GPU (%.0f MB)", where ? where->name.c_str() : "", where ? ", " : "", k.eye.y,
                          st.terrainDraws, st.plantDraws, static_cast<double>(st.trianglesSubmitted) / 1e6, st.resident, static_cast<double>(st.gpuBytes) / 1048576.0);
            caption_ += line;
        }
        return c;
    }
    auto whence = [](float deg) { return (deg < 45.0f || deg > 315.0f) ? "de trás" : deg < 135.0f ? "da direita" : deg < 225.0f ? "da frente" : "da esquerda"; };
    // Things thrown at the player: real bodies that fly in from 1.8 m away and land on the part
    // aimed at (deg: 0 = from behind, 90 = from the right). The collision is what moves him.
    auto throwAt = [&](const PropDef& def, int part, float deg, float speed, const char* what) {
        const glm::vec3 dir    = YawQuat(p->Yaw()) * DirFromYaw(Radians(deg));
        const glm::vec3 target = p->GetRagdoll().PartPose(part).pos;
        sim_.Launch(def, target - dir * 1.8f, target, speed);
        char buf[160];
        std::snprintf(buf, sizeof buf, "%s: %.2g kg a %.0f m/s = %.0f N.s, %s", what, def.mass, speed, def.mass * speed, whence(deg));
        shoveText_  = buf;
        shoveUntil_ = t + 2.6f;
    };
    auto thing = [](const char* name, float mass, const glm::vec3& color, float radius, const glm::vec3& half = glm::vec3(0.0f)) {
        PropDef d;
        d.name  = name;
        d.mass  = mass;
        d.color = color;
        if (radius > 0.0f) d.shape.type = ShapeDesc::Sphere, d.shape.radius = radius;
        else d.shape.type = ShapeDesc::Box, d.shape.half = half;
        d.restitution = 0.25f;
        return d;
    };
    // The test ram: an arrow of 6 kg, padded (it hardly bounces). 5 m/s of it is a 30 N s shove.
    auto ram = [&]() {
        PropDef d     = thing("ram", 6.0f, {0.95f, 0.10f, 0.06f}, 0.0f, {0.07f, 0.07f, 0.30f});
        d.restitution = 0.02f;
        d.harm        = 0.0f;
        return d;
    };
    auto shootAt = [&](const WeaponDef& weapon, int part, float deg, const char* what) {
        const glm::vec3 dir    = YawQuat(p->Yaw()) * DirFromYaw(Radians(deg));
        const glm::vec3 target = p->GetRagdoll().PartPose(part).pos;
        BulletShot shot;
        shot.shooter = -1;
        shot.from    = target - dir * 8.0f;
        shot.dir     = dir;
        shot.weapon  = weapon;
        sim_.Fire(shot);
        shoveTo_    = target - dir * 0.25f;
        shoveFrom_  = shoveTo_ - dir * 0.8f;
        arrowUntil_ = t + 0.9f;
        char buf[160];
        std::snprintf(buf, sizeof buf, "%s, %s (%.0f N.s)", what, whence(deg), weapon.impulse);
        shoveText_  = buf;
        shoveUntil_ = t + 2.8f;
    };
    auto spawn = [&](const PropDef& def, float height, float forward = 0.55f) {
        int idx = sim_.AddProp(def, {p->Position() + p->Forward() * forward + kUp * height, kQuatIdentity});
        if (height > 0.3f) sim_.Physics().SetKinematic(sim_.Props()[idx].body, true);
    };
    auto circle = [&](float from, float seconds) {  // one full turn of the stick, starting forwards
        float a = kTwoPi * (lt - from) / seconds;
        c.move  = {std::sin(a), std::cos(a)};
    };
    auto taps = [&](float period) { return std::fmod(lt, period) < 0.1f; };
    switch (index) {
        case 9:  // the whole routine with the hatchback
            c.vehicle = at(0.6f) || at(13.2f);
            if (p->Driving()) {
                if (lt < 9.8f) pedals(0.8f, lt > 8.4f ? 0.5f : 0.0f);
                else if (carSpeed > 0.4f) pedals(-1.0f);
            }
            break;
        case 10:  // sports car
            if (lt < 5.0f) pedals(1.0f);
            else if (lt < 7.0f) pedals(0.4f, 0.8f);
            else if (lt < 9.0f) pedals(0.6f, -0.8f);
            else if (lt < 10.4f) pedals(0.0f, 0.9f, true);
            else if (lt < 12.5f) pedals(1.0f, -0.4f);
            else if (carSpeed > 0.4f) pedals(-1.0f);
            break;
        case 11:  // pickup on the skid pad
            if (lt < 9.5f) pedals(lt < 3.0f ? 0.8f : 0.55f, 0.62f);
            else if (lt < 11.0f) pedals(0.5f, -0.9f);
            else if (carSpeed > 0.4f) pedals(-1.0f);
            break;
        case 12:  // wall
        case 13:  // another car
            if (lt > 0.5f && lt < 7.0f) pedals(1.0f);
            break;
        case 104: {  // low through the cluster lab's field, up over it, then 1 px and 16 px in turn
            const float     u   = std::clamp(lt / 14.0f, 0.0f, 1.0f);
            const float     w   = std::clamp((lt - 14.0f) / 10.0f, 0.0f, 1.0f);
            const float     up  = w * w * (3.0f - 2.0f * w);
            const glm::vec3 eye = glm::mix(glm::vec3(0.0f, 1.6f, 2.0f), glm::vec3(0.0f, 2.2f, 70.0f), u) + glm::vec3(0.0f, 30.0f * up, 0.0f);
            const glm::vec3 at3 = eye + 40.0f * glm::vec3(0.0f, -0.08f - 0.5f * up, 1.0f);
            char            cam[200];
            std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, at3.x, at3.y, at3.z);
            dev_.camera       = cam;
            const bool coarse = lt >= 24.0f && lt < 35.0f && static_cast<int>((lt - 24.0f) / 3.0f) % 2 == 1;
            se::ClusterRenderer::Pixels() = coarse ? 16.0f : 1.0f;
            caption_ = std::string(kSegments[index].caption) + (coarse ? "   |   ERRO ATE 16 PIXELS: agora a troca de detalhe aparece" : "");
            break;
        }
        case 105: {  // the gym drawn back from its spawn, then the apartment's living room; F9's views in turn
            const bool      gym = lt < 18.0f;
            const float     u   = gym ? std::clamp(lt / 16.0f, 0.0f, 1.0f) : std::clamp((lt - 18.0f) / 16.0f, 0.0f, 1.0f);
            const float     k   = u * u * (3.0f - 2.0f * u);
            glm::vec3       eye, at3;
            if (gym) {
                eye = glm::mix(glm::vec3(-6.0f, 2.2f, -5.0f), glm::vec3(-40.0f, 14.0f, -48.0f), k);
                at3 = glm::vec3(4.0f, 1.0f, 8.0f);
            } else {  // (the apartment: 140 m west, 30 m up; scene.ps1's apartment_living, turned slowly)
                eye = glm::vec3(-140.0f, 30.0f, 0.0f) + glm::vec3(1.2f, 1.6f, 4.9f);
                at3 = glm::vec3(-140.0f, 30.0f, 0.0f) + glm::mix(glm::vec3(6.6f, 0.8f, 5.0f), glm::vec3(4.0f, 0.9f, 0.5f), k);
            }
            char cam[200];
            std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, at3.x, at3.y, at3.z);
            dev_.camera = cam;
            const float inPart = gym ? lt : lt - 18.0f;
            se::ClusterRenderer::View() = lt >= 35.0f ? 0 : std::min(static_cast<int>(inPart / 3.6f), se::ClusterRenderer::kViewModes - 1);
            caption_ = std::string(kSegments[index].caption) + "   |   " + (gym ? "academia, camera se afastando" : "apartamento (com lightmap)");
            break;
        }
        case 106: {  // along the crowd's first row, then up over all of it; F9's views in turn from 24 s
            const float     u   = std::clamp(lt / 12.0f, 0.0f, 1.0f);
            const float     w   = std::clamp((lt - 12.0f) / 10.0f, 0.0f, 1.0f);
            const float     k   = u * u * (3.0f - 2.0f * u), up = w * w * (3.0f - 2.0f * w);
            const glm::vec3 eye = glm::mix(glm::vec3(-16.0f, 1.6f, 2.5f), glm::vec3(14.0f, 1.6f, 2.5f), k) + up * glm::vec3(-14.0f, 16.0f, -12.0f);
            const glm::vec3 at3 = glm::mix(glm::vec3(eye.x + 4.0f, 1.0f, 9.0f), glm::vec3(0.0f, 0.0f, 24.0f), up);
            char            cam[200];
            std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, at3.x, at3.y, at3.z);
            dev_.camera = cam;
            se::ClusterRenderer::View() = lt < 24.0f || lt >= 35.0f ? 0 : std::min(static_cast<int>((lt - 24.0f) / 2.4f), se::ClusterRenderer::kViewModes - 1);
            const se::AutoClusterStats& a = se::Application::Get().GetRenderer().GetSceneRenderer().AutoClustering().Stats();
            caption_ = std::string(kSegments[index].caption) + "   |   " + std::to_string(sim_.GetLevel().extras.size()) + " figurantes, " +
                       std::to_string(a.SkinnedPlaced) + " em clusters";
            break;
        }
        case 102: {  // the torch in the lab's tunnel, then its colour room, swept slowly; its bounce on and off
            dev_.camera.clear();
            const bool tunnel = lt < 16.0f;
            if (at(0.0f)) sim_.TeleportPlayerTo("gi_tunnel_in");
            if (at(16.0f)) sim_.TeleportPlayerTo("gi_color_in");
            if (render_.NightVision()) render_.ToggleNightVision();
            const bool lit    = lt < 31.0f;
            const bool bounce = static_cast<int>(lt / 4.0f) % 2 == 0;
            render_.SetFlashlight(lit);
            render_.SetTorchBounce(bounce);
            // Down the tunnel (yaw 0) to its left wall and to the branch on the right and back; in
            // the room from the blue wall round to the red one, a little down.
            const float swing = std::sin(lt * (2.0f * kPi / 8.0f));
            if (tunnel) sim_.Camera().SetAngles(Radians(25.0f * swing), -0.05f);
            else sim_.Camera().SetAngles(Radians(20.0f + 30.0f * swing), -0.12f);
            caption_ = std::string(kSegments[index].caption) + (bounce ? "   |   REBATIDA LIGADA" : "   |   REBATIDA DESLIGADA: so o feixe");
            if (at(31.0f)) render_.SetTorchBounce(true);
            break;
        }
        case 103: {  // the pool: in off the east wall, on top, a dive, under, up, out over the wall
            const float west = -0.5f * kPi, east = 0.5f * kPi, north = 0.0f;
            const char* what = "";
            dev_.camera.clear();
            if (at(0.0f)) {
                sim_.TeleportPlayer({-6.4f, 4.02f, 4.4f}, west);
                sim_.Camera().SetAngles(west, -0.15f);
            }
            if (lt < 1.6f) what = "do alto da parede para dentro d'agua";
            if (lt >= 0.6f && lt < 1.6f) c.move.y = 1.0f;
            if (lt >= 1.6f && lt < 4.5f) what = "parado: boia, a cabeca fora d'agua";
            if (lt >= 4.5f && lt < 10.5f) {
                what     = lt < 8.5f ? "nadando na superficie" : "nadando rapido (Shift)";
                c.move.y = 1.0f;
                c.sprint = lt >= 8.5f;
            }
            if (at(10.5f)) sim_.Camera().SetAngles(east, -0.15f);
            if (lt >= 10.5f && lt < 12.0f) what = "volta", c.move.y = 1.0f;
            if (lt >= 12.0f && lt < 13.2f) what = "mergulho (C)", c.move.y = 1.0f, c.swimDown = true;
            if (lt >= 13.2f && lt < 15.5f) what = "submerso: a camera olha para baixo, ele desce", c.move.y = 1.0f, sim_.Camera().SetAngles(east, Radians(-25.0f));
            if (lt >= 15.5f && lt < 18.0f) what = "submerso: camera no nivel, ele segue na mesma altura", c.move.y = 1.0f, sim_.Camera().SetAngles(east, Radians(-3.0f));
            if (lt >= 18.0f && lt < 21.0f) what = "camera para cima: ele sobe e sai na superficie", c.move.y = 1.0f, sim_.Camera().SetAngles(north, Radians(35.0f));
            if (at(21.0f)) sim_.Camera().SetAngles(north, -0.15f);
            if (lt >= 21.0f && lt < 23.0f) what = "parado de novo: boia";
            if (at(23.0f)) sim_.Camera().SetAngles(east, -0.15f);
            if (lt >= 23.0f && lt < 27.0f) what = "ate a borda e para fora (Espaco)", c.move.y = 1.0f;
            if (at(26.0f)) c.jump = true;
            if (lt >= 27.0f) what = "fora d'agua, em pe na parede";
            const SwimStatus& s = p->Swim();
            // Where each phase ends, as numbers (the run's log: no picture needed to see it went right).
            for (const float mark : {1.55f, 4.45f, 10.45f, 13.15f, 15.45f, 17.95f, 20.95f, 22.95f, 29.9f})
                if (at(mark))
                    std::printf("## tour 103 t %4.1f %-9s %-10s depth %5.2f vy %5.2f pitch %5.1f feet %6.2f %5.2f %5.2f clip %s%c", mark, ToString(p->State()),
                                p->Swimming() ? (s.under ? "under" : "on top") : "out", s.depth, s.vel.y, Degrees(s.pitch), p->Position().x, p->Position().y, p->Position().z,
                                s.clip.c_str(), 10);
            char buf[160];
            std::snprintf(buf, sizeof(buf), "   |   %s   |   %s  pes a %.2f m  vy %.2f", what, p->Swimming() ? (s.under ? "SUBMERSO" : "SUPERFICIE") : "FORA", s.depth, s.vel.y);
            caption_ = std::string(kSegments[index].caption) + buf;
            break;
        }
        case 101: {  // the world volume's light on and off, every 3 s (on at the start and the end)
            const bool on = static_cast<int>(lt / 3.0f) % 2 == 0;
            render_.SetWorldGi(on);
            caption_ = std::string(kSegments[index].caption) + (on ? "   |   LIGADO: o ceu cortado pelo que se ve dele, mais a luz rebatida" : "   |   DESLIGADO: o ceu inteiro em todo lugar");
            break;
        }
        case 36:  // the city on foot: the launcher at a wall across the street, then at a parked car
            if (at(0.4f)) c.pickWeapon = static_cast<int>(WeaponModel::GrenadeLauncher);
            if (at(2.0f)) sim_.Camera().SetAngles(Radians(70.0f), 0.03f);
            c.aim = lt >= 2.4f;
            if (at(3.4f) || at(5.2f)) c.fire = true;
            if (at(7.2f)) sim_.Camera().SetAngles(Radians(10.5f), 0.0f);
            if (at(8.4f)) c.fire = true;
            break;
        case 37: {  // a lap of the south-west block, keeping to the right-hand lane
            static const glm::vec2 kLap[] = {{-2.4f, -8.0f},  {-8.0f, -2.4f},  {-52.0f, -2.4f}, {-57.6f, -8.0f}, {-57.6f, -52.0f}, {-52.0f, -57.6f},
                                             {-8.0f, -57.6f}, {-2.4f, -52.0f}, {-2.4f, -8.0f},  {-8.0f, -2.4f},  {-30.0f, -2.4f}};
            constexpr int          kPoints = static_cast<int>(sizeof(kLap) / sizeof(kLap[0]));
            if (car && lt > 0.5f) {
                const glm::vec3 at3  = car->vehicle.ToWorld(glm::vec3(0.0f));
                const glm::vec3 fwd3 = car->vehicle.ToWorld({0.0f, 0.0f, 1.0f}) - at3, left3 = car->vehicle.ToWorld({1.0f, 0.0f, 0.0f}) - at3;
                while (tourLap_ < kPoints - 1 && glm::distance(glm::vec2(at3.x, at3.z), kLap[tourLap_]) < 5.0f) ++tourLap_;
                const glm::vec2 to   = kLap[tourLap_] - glm::vec2(at3.x, at3.z);
                const float     dist = glm::length(to);
                const glm::vec3 dir  = SafeNormalize(glm::vec3(to.x, 0.0f, to.y), fwd3);
                // Slow into each corner (the next point is near, or off to the side), 50 km/h between them.
                const bool  last   = tourLap_ == kPoints - 1;
                const float off    = std::abs(glm::dot(dir, left3));
                const float target = last && dist < 12.0f ? 0.0f : (dist < 16.0f || off > 0.35f) ? 6.5f : 13.5f;
                const float steer  = std::clamp(glm::dot(dir, left3) * 2.4f, -1.0f, 1.0f);
                pedals(carSpeed < target ? 0.75f : carSpeed > target + 1.5f ? -0.7f : 0.0f, steer);
            }
            break;
        }
        case 39:    // the player runs from the squad: from above and behind them
        case 40:    // the same, from over the shoulder of whoever is after them
        case 41:    // seen across the yard, then gone into the hut's back room: with whoever goes to look
        case 42:    // one officer behind its cover, from in front: down, up, fire, down
        case 66:    // two of them go down at once: the squad falls back
        case 67:    // a stand-off behind the low wall, and the squad going in
        case 68:    // the ways they take round the player's line of fire, from high up
        case 69:    // searching in file: from behind the last in line
        case 70:    // seen running west, gone: the searchers fan out the way they were going
        case 71: {  // seen standing, gone over the north wall: the sweep's middle drifts after them
            if ((index == 41 || index == 69) && at(2.0f)) sim_.TeleportPlayerTo("police_backroom");
            PoliceSquad* squad = sim_.Police();
            static const std::string other = Env("LOCO_TOUR_CAMERA");
            if (!squad || squad->Cops().empty()) break;
            static int       who = 0;
            static float     held = 0.0f, fleeIn = 0.0f, yaw = 0.0f;
            static glm::vec3 eye{0.0f}, target{0.0f}, fleeTo{0.0f};
            const auto&      cops   = squad->Cops();
            const int        count  = static_cast<int>(cops.size());
            // (Where the player is, on the ground: knocked down, the body is not where its feet were.)
            const glm::vec3  player{p->ChestWorld().x, squad->Nav().Ground(), p->ChestWorld().z};
            const float      step   = tourPrev_ < 0.0f ? 0.0f : lt - tourPrev_;
            const bool       fresh  = tourPrev_ < 0.0f;
            squad->tuning.holdFire  = index == 39;  // (the first run is to see how they move: nobody fires)
            // Two of them, the two nearest the player, fall at once: a third of the squad.
            if (index == 66 && at(8.0f)) {
                std::vector<std::pair<float, int>> near_;
                for (int k = 0; k < count; ++k) {
                    if (const Character* oc = sim_.GetCharacter(cops[static_cast<size_t>(k)].character); oc && oc->Alive()) near_.push_back({glm::length(Flatten(oc->Position() - player)), k});
                }
                std::sort(near_.begin(), near_.end());
                for (size_t k = 0; k < near_.size() && k < 2; ++k) sim_.GetCharacter(cops[static_cast<size_t>(near_[k].second)].character)->SetHealth(0.0f);
            }
            // An officer hurt on its way somewhere, twice (a red ring where: the others' ways go round
            // it); and the player in the middle of the yard at 16 s, for ways round the new line.
            if (index == 68 && (at(7.0f) || at(12.0f))) {
                for (const Cop& cop : cops) {
                    Character* oc = sim_.GetCharacter(cop.character);
                    if (!oc || !oc->Alive() || oc->Health() < 40.0f || (cop.state != Cop::State::ToCover && cop.state != Cop::State::Advance)) continue;
                    oc->SetHealth(oc->Health() - 10.0f);
                    break;
                }
            }
            if (index == 68 && at(16.0f)) sim_.TeleportPlayerTo("police_mid");
            auto body = [&](int k) { return sim_.GetCharacter(cops[static_cast<size_t>(k)].character); };
            auto up   = [&](int k) { const Character* c = body(k); return c && c->Alive(); };
            // 70: seen standing in the open, then running west, and gone into the hut's back room once
            // 24 m along (a teleport is not seen: the squad has where they were and the way they went).
            static bool hidden = false;
            if (index == 71) {
                if (fresh) hidden = false, sim_.TeleportPlayer({-4.0f, 0.0f, 14.0f}, Radians(180.0f));
                if (!hidden && lt > 2.5f) sim_.TeleportPlayer({0.0f, 0.0f, 56.0f}, Radians(180.0f)), hidden = true;
            }
            if (index == 70) {
                if (fresh) hidden = false, sim_.TeleportPlayer({6.0f, 0.0f, -8.0f}, Radians(-90.0f)), yaw = Radians(-90.0f);
                if (!hidden && lt > 2.5f && p->State() == BodyState::Locomotion) {
                    if (player.x <= -18.0f) {
                        sim_.TeleportPlayerTo("police_backroom");
                        hidden = true;
                    } else {
                        yaw += std::clamp(WrapAngle(Radians(-90.0f) - yaw), -3.2f * step, 3.2f * step);
                        sim_.Camera().SetAngles(yaw, 0.05f);
                        c.move   = {0.0f, 1.0f};
                        c.sprint = true;
                    }
                }
            }
            // The player runs: wherever keeps the squad furthest off, looked for again twice a second.
            if (index <= 40) {
                if (fresh) fleeIn = 0.0f, fleeTo = player, yaw = std::atan2(sim_.Camera().FlatForward().x, sim_.Camera().FlatForward().z);
                fleeIn -= step;
                if (lt > 2.5f && p->State() == BodyState::Locomotion) {
                    if (fleeIn <= 0.0f || glm::length(Flatten(fleeTo - player)) < 2.5f) {
                        fleeIn = 0.5f;
                        fleeTo = squad->FleeFrom(player, glm::length(Flatten(p->Velocity())) > 1.0f ? p->Velocity() : sim_.Camera().FlatForward());
                    }
                    const glm::vec3 to = Flatten(fleeTo - player);
                    if (glm::length(to) > 0.5f) {
                        // (The player goes where the camera looks: the camera is turned, no faster than a hand turns it.)
                        const float want = std::atan2(to.x, to.z);
                        yaw += std::clamp(WrapAngle(want - yaw), -3.2f * step, 3.2f * step);
                        sim_.Camera().SetAngles(yaw, 0.05f);
                        c.move   = {0.0f, 1.0f};
                        c.sprint = true;
                    }
                }
            }
            if (!other.empty()) break;
            glm::vec3 wantEye, wantTarget, head;
            bool      cut = fresh;
            if (index == 39 || (index >= 66 && index <= 68)) {
                // Above the player, on the side away from the squad, looking back at it: the one who
                // runs in front, those who come after and round them beyond.
                glm::vec3 squadAt(0.0f);
                int       n = 0;
                for (int k = 0; k < count; ++k) {
                    if (up(k)) squadAt += body(k)->Position(), ++n;
                }
                const glm::vec3 to = n ? SafeNormalize(Flatten(squadAt / static_cast<float>(n) - player), sim_.Camera().FlatForward()) : sim_.Camera().FlatForward();
                // (68: high above, for the ways drawn on the floor.)
                wantEye    = index == 68 ? player - to * 12.0f + kUp * 22.0f : player - to * 7.5f + kUp * 8.0f;
                wantTarget = player + to * 7.0f + kUp * 0.6f;
                head       = player + kUp * 1.5f;
            } else if (index == 71) {
                // From the south, high above the sweep's middle and the searchers: the grey dot and its
                // ring creeping up the yard toward where the player really is (past the north wall),
                // the searchers with it. (High above everything: no pulling in from walls, which put
                // the eye behind the yard's wall when the player was past it.)
                glm::vec3 mid = player;
                if (hidden && squad->Searching()) {
                    mid   = squad->SearchCentre();
                    int n = 1;
                    for (int k = 0; k < count; ++k) {
                        if (up(k) && cops[static_cast<size_t>(k)].state == Cop::State::Search) mid += body(k)->Position(), ++n;
                    }
                    mid /= static_cast<float>(n);
                }
                mid        = glm::vec3(mid.x, 0.0f, std::min(mid.z, 44.0f));
                wantEye    = mid + glm::vec3(0.0f, 18.0f, -20.0f);
                wantTarget = mid + glm::vec3(0.0f, 0.0f, 6.0f);
                head       = wantEye;
            } else if (index == 70 && (!hidden || !squad->Searching())) {
                // Running, and after: behind and above the player, looking the way they run.
                const glm::vec3 west{-1.0f, 0.0f, 0.0f};
                wantEye    = player - west * 6.0f + kUp * 4.0f;
                wantTarget = player + west * 8.0f + kUp * 0.8f;
                head       = player + kUp * 1.5f;
            } else if (index == 70) {
                // The search: above and behind the point the fan opens from, looking out along it,
                // far enough back to hold the ones going out along their lines.
                const glm::vec3 dir = glm::dot(squad->LostDir(), squad->LostDir()) > 0.5f ? squad->LostDir() : glm::vec3(-1.0f, 0.0f, 0.0f);
                glm::vec3       mid = squad->LostFrom();
                int             n   = 1;
                for (int k = 0; k < count; ++k) {
                    if (up(k) && (cops[static_cast<size_t>(k)].fanning || cops[static_cast<size_t>(k)].file >= 0)) mid += body(k)->Position(), ++n;
                }
                mid /= static_cast<float>(n);
                wantEye    = mid - dir * 11.0f + kUp * 10.0f;
                wantTarget = mid + dir * 7.0f + kUp * 0.5f;
                head       = mid + kUp * 1.5f;
            } else if (index == 69) {
                // Behind the last of the longest file, under the hut's roof, looking past the file to
                // its leader; once the files are gone, on with the same two a while.
                static int lead = -1, last = -1;
                if (fresh) lead = last = -1;
                const PoliceSquad::File* longest = nullptr;
                for (const PoliceSquad::File& f : squad->Files()) {
                    if (!longest || f.who.size() > longest->who.size()) longest = &f;
                }
                if (longest) lead = longest->who.front(), last = longest->who.back();
                if (lead >= 0 && !up(lead)) lead = last;
                if (last >= 0 && !up(last)) last = lead;
                if (lead >= 0 && up(lead)) {
                    const glm::vec3 front = body(lead)->Position(), back = body(last)->Position();
                    const glm::vec3 to    = lead == last ? SafeNormalize(Flatten(body(lead)->Forward()), kFwd) : SafeNormalize(Flatten(front - back), kFwd);
                    wantEye    = back - to * 3.2f + kUp * 2.3f;
                    wantTarget = front + to * 2.5f + kUp * 0.9f;
                    head       = back + kUp * 1.5f;
                } else {
                    // No file yet: behind whichever officer is nearest the hut, on its way there.
                    // (A fixed view of the hut showed nothing moving for the first twenty seconds.)
                    int   nearest = -1;
                    float best    = 1e30f;
                    for (int k = 0; k < count; ++k) {
                        if (!up(k)) continue;
                        const float d = glm::length(Flatten(body(k)->Position() - player));
                        if (d < best) best = d, nearest = k;
                    }
                    if (nearest >= 0) {
                        const glm::vec3 at = body(nearest)->Position();
                        const glm::vec3 to = SafeNormalize(Flatten(player - at), kFwd);
                        wantEye    = at - to * 4.0f + kUp * 2.6f;
                        wantTarget = at + to * 6.0f + kUp * 0.8f;
                        head       = at + kUp * 1.5f;
                    } else {
                        wantEye    = glm::vec3(-24.0f, 6.0f, 9.0f);
                        wantTarget = glm::vec3(-32.0f, 0.8f, -1.0f);
                        head       = wantTarget;
                    }
                }
            } else {
                // Whose shoulder: the one cutting them off or the nearest (40), the nearest to the
                // player (41), one that is showing itself to shoot (42). A change of officer is a
                // cut, not a flight across the yard.
                int want = who;
                held += step;
                if (fresh || held > (index == 42 ? 2.6f : 5.0f) || !up(who)) {
                    float best = 1e30f;
                    for (int k = 0; k < count; ++k) {
                        if (!up(k)) continue;
                        const Cop& cop = cops[static_cast<size_t>(k)];
                        float      d   = glm::length(Flatten(body(k)->Position() - player));
                        if (index == 42) {
                            if (k == who && cop.state != Cop::State::Peek && cop.state != Cop::State::Hide) d += 200.0f;
                            if (cop.state == Cop::State::Peek) d -= 100.0f;
                            else if (cop.state == Cop::State::Hide) d -= 50.0f;
                        } else if (cop.sees) {
                            d -= 20.0f;
                        }
                        if (index == 40 && k == who) d += 12.0f;  // (a turn each: the chase from more than one side)
                        else if (k == who) d -= 4.0f;             // (not off to another for a metre's difference)
                        if (d < best) best = d, want = k;
                    }
                }
                for (int k = 0; k < count && !up(want); ++k) want = (want + 1) % count;
                if (!up(want)) break;
                cut = cut || want != who;
                if (cut) held = 0.0f;
                who = want;
                const Character* oc  = body(who);
                const glm::vec3  at3 = oc->Position();
                glm::vec3        to  = SafeNormalize(Flatten(player - at3), oc->Forward());
                // (Searching, nobody knows where the player is: the camera looks where the officer goes.)
                if (index == 41 && squad->Searching() && !cops[static_cast<size_t>(who)].sees) to = SafeNormalize(Flatten(oc->Forward()), to);
                const glm::vec3 side = glm::cross(kUp, to);
                if (index == 42) {
                    wantEye    = at3 + to * 3.3f + side * 2.1f + kUp * 1.55f;
                    wantTarget = at3 + kUp * 1.05f;
                } else {
                    wantEye    = at3 - to * 3.6f + side * 1.2f + kUp * 2.1f;
                    wantTarget = at3 + to * 5.0f + kUp * 1.15f;
                }
                head = at3 + kUp * 1.5f;
            }
            const float k = cut ? 1.0f : 1.0f - std::exp(-step * (index == 39 ? 2.2f : index >= 69 && index <= 71 ? 2.5f : 4.0f));
            eye    += (wantEye - eye) * k;
            target += (wantTarget - target) * k;
            // Never from inside a wall: the eye comes in to this side of whatever stands between it
            // and the head it follows.
            glm::vec3 seen = eye;
            {
                RayHit hit;
                if (sim_.Physics().Raycast(head, eye, hit, loco::Layer::Static | loco::Layer::Vehicle | loco::Layer::Prop)) {
                    const glm::vec3 back = eye - head;
                    const float     len  = glm::length(back), free = std::max(glm::distance(head, hit.point) - 0.3f, 0.35f);
                    if (free < len) seen = head + back / len * free + kUp * (0.5f * (len - free) / len);  // (and a little higher, the nearer it has to come)
                }
            }
            char cam[128];
            std::snprintf(cam, sizeof cam, "look:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f", seen.x, seen.y, seen.z, target.x, target.y, target.z);
            dev_.camera = cam;
            break;
        }
        case 43:    // the player gets away in a car: officers take the cars that stand about and go after
        case 44:    // a grenade among them; then a frightened squad, firing over its cover without looking
        case 45: {  // the player turns on them: a weapon held on one, then a run straight at another
            PoliceSquad* squad = sim_.Police();
            if (!squad || squad->Cops().empty()) break;
            static std::vector<glm::vec3> corners, way;
            static size_t                 corner = 0, leg = 0;
            static float                  replan = 0.0f, held = 0.0f;
            static int                    who = -1;
            static glm::vec3              eye{0.0f}, target{0.0f}, grenade{0.0f};
            const auto&                   cops  = squad->Cops();
            const bool                    fresh = tourPrev_ < 0.0f;
            const float                   step  = fresh ? 0.0f : lt - tourPrev_;
            const glm::vec3               player{p->ChestWorld().x, squad->Nav().Ground(), p->ChestWorld().z};
            auto body = [&](int k) { return sim_.GetCharacter(cops[static_cast<size_t>(k)].character); };
            glm::vec3 wantEye = eye, wantTarget = target, head = player + kUp * 1.5f;
            bool      cut = fresh;
            if (fresh) who = -1, held = 0.0f;
            held += step;
            if (index == 43) {
                Car* mine = sim_.PlayerCar();
                if (fresh) {
                    corners.clear(), way.clear();
                    corner = 0, leg = 0, replan = 0.0f;
                    for (const glm::vec2 k : {glm::vec2(1, 1), glm::vec2(-1, 1), glm::vec2(-1, -1), glm::vec2(1, -1)}) {
                        glm::vec3 open;
                        if (squad->CarNav().Nearest({k.x * 34.0f, squad->Nav().Ground(), k.y * 34.0f}, open, 14.0f)) corners.push_back(open);
                    }
                }
                // Round the yard for forty seconds, then to a stand and out.
                if (mine && !corners.empty() && lt > 1.5f) {
                    const glm::vec3 pos = mine->vehicle.Origin().pos;
                    if (glm::length(Flatten(corners[corner] - pos)) < 7.0f) corner = (corner + 1) % corners.size(), replan = 0.0f;
                    replan -= step;
                    if (replan <= 0.0f) {
                        replan = 0.4f, leg = 0;
                        way.clear();
                        glm::vec3 a, b;
                        if (squad->CarNav().Nearest(pos, a, 5.0f) && squad->CarNav().Nearest(corners[corner], b, 5.0f)) squad->CarNav().FindPath(a, b, way);
                    }
                    const glm::vec3  aim = way.empty() ? corners[corner] : PoliceSquad::Along(way, leg, pos, 7.0f);
                    const DriveInput d   = PoliceSquad::SteerAt(*mine, aim, lt > 40.0f ? 0.0f : 10.0f);
                    c.throttle = d.forward, c.brake = d.backward, c.steer = d.steer, c.handbrake = d.handbrake > 0.5f;
                    c.vehicle  = at(43.5f);
                }
                // With whoever is at a wheel (the nearest to the player), else whoever is going to a car,
                // else the player's own car: from behind and above, looking on to the player.
                int   want = who;
                if (fresh || held > 6.0f || who < 0 || !body(who)->Alive() || (cops[static_cast<size_t>(who)].state != Cop::State::Drive && held > 1.5f)) {
                    float best = 1e30f;
                    want       = -1;
                    for (int k = 0; k < static_cast<int>(cops.size()); ++k) {
                        const Cop& cop = cops[static_cast<size_t>(k)];
                        if (!body(k)->Alive()) continue;
                        float d = glm::length(Flatten(body(k)->Position() - player));
                        if (cop.state != Cop::State::Drive) d += 500.0f;
                        else if (!body(k)->Driving()) d += 200.0f;
                        if (k == who) d -= 6.0f;
                        if (d < best) best = d, want = k;
                    }
                }
                cut = cut || want != who;
                if (cut) held = 0.0f;
                who = want;
                if (who >= 0) {
                    const Character* oc  = body(who);
                    const bool       inCar = oc->Driving();
                    const glm::vec3  at3 = oc->Position();
                    const glm::vec3  to  = SafeNormalize(Flatten(player - at3), oc->Forward());
                    wantEye    = at3 - to * (inCar ? 8.5f : 4.2f) + glm::cross(kUp, to) * (inCar ? 2.2f : 1.3f) + kUp * (inCar ? 3.8f : 2.2f);
                    wantTarget = at3 + to * 6.0f + kUp * 1.0f;
                    head       = at3 + kUp * (inCar ? 2.0f : 1.5f);
                }
            } else if (index == 45) {
                if (fresh) sim_.GiveWeapon(*p, WeaponModel::Pistol, true);
                // Whom: the nearest the player has a line to; another one for the run.
                if (fresh || who < 0 || !body(who)->Alive() || at(16.0f)) {
                    float best = 1e30f;
                    int   want = who;
                    for (int k = 0; k < static_cast<int>(cops.size()); ++k) {
                        if (!body(k)->Alive()) continue;
                        float d = glm::length(Flatten(body(k)->Position() - player));
                        if (!CoverMap::Clear(p->HeadWorld(), body(k)->ChestWorld(), sim_.Physics())) d += 100.0f;
                        if (k == who) d += 40.0f;
                        if (d < best) best = d, want = k;
                    }
                    cut = cut || want != who;
                    who = want;
                }
                if (who >= 0) {
                    const Character* oc = body(who);
                    const glm::vec3  at3 = oc->Position(), on = oc->ChestWorld() - sim_.Camera().Position();
                    // The weapon on it; then at it, at a run.
                    if (lt > 5.0f) sim_.Camera().SetAngles(std::atan2(on.x, on.z), std::atan2(on.y, glm::length(Flatten(on))));
                    c.aim = lt > 6.0f && lt < 16.0f;
                    if (lt >= 18.0f && glm::length(Flatten(at3 - player)) > 3.0f) c.move = {0.0f, 1.0f}, c.sprint = true;
                    const glm::vec3 to   = SafeNormalize(Flatten(player - at3), oc->Forward());
                    const glm::vec3 side = glm::cross(kUp, to);
                    wantEye    = at3 + to * 3.9f + side * 2.5f + kUp * 1.8f;
                    wantTarget = at3 + kUp * 1.05f;
                    head       = at3 + kUp * 1.5f;
                }
            } else {
                // A grenade put down at the heels of the officer in the middle of them, its fuse burning.
                if (at(7.0f)) {
                    glm::vec3 middle(0.0f);
                    for (int k = 0; k < static_cast<int>(cops.size()); ++k) middle += body(k)->Position() / static_cast<float>(cops.size());
                    int near_ = 0;
                    for (int k = 1; k < static_cast<int>(cops.size()); ++k) {
                        if (glm::distance(body(k)->Position(), middle) < glm::distance(body(near_)->Position(), middle)) near_ = k;
                    }
                    grenade = body(near_)->Position() + SafeNormalize(Flatten(body(near_)->Position() - player), kFwd) * 1.0f;
                    BulletShot shot;
                    shot.shooter = 0;
                    shot.from    = grenade + kUp * 0.9f;
                    shot.dir     = -kUp;
                    shot.weapon  = PropLibrary::Weapon(WeaponModel::GrenadeLauncher).weapon;
                    sim_.Launch(shot);
                    cut = true;
                }
                if (lt > 15.0f) {
                    for (Cop& cop : squad->Edit()) cop.fear = 0.85f;
                }
                if (lt >= 7.0f && lt < 14.0f) {
                    // The grenade and those who run from it, from the player's side and above.
                    const glm::vec3 to = SafeNormalize(Flatten(grenade - player), kFwd);
                    wantEye    = grenade - to * 11.0f + kUp * 6.5f;
                    wantTarget = grenade + kUp * 0.4f;
                    head       = grenade + kUp * 1.5f;
                } else {
                    // One officer, from in front: before, one that shows itself; after, one firing blind.
                    int want = who;
                    if (fresh || at(14.0f) || held > 3.2f || who < 0 || !body(who)->Alive()) {
                        float best = 1e30f;
                        for (int k = 0; k < static_cast<int>(cops.size()); ++k) {
                            const Cop& cop = cops[static_cast<size_t>(k)];
                            if (!body(k)->Alive()) continue;
                            float d = glm::length(Flatten(body(k)->Position() - player));
                            if (cop.blind) d -= 200.0f;
                            else if (cop.state == Cop::State::Peek) d -= 100.0f;
                            else if (cop.state == Cop::State::Hide) d -= 50.0f;
                            if (k == who) d += 30.0f;
                            if (d < best) best = d, want = k;
                        }
                    }
                    cut = cut || want != who;
                    if (cut) held = 0.0f;
                    who = want;
                    if (who >= 0) {
                        const glm::vec3 at3  = body(who)->Position();
                        const glm::vec3 to   = SafeNormalize(Flatten(player - at3), body(who)->Forward());
                        const glm::vec3 side = glm::cross(kUp, to);
                        wantEye    = at3 + to * 3.6f + side * 2.3f + kUp * 1.7f;
                        wantTarget = at3 + kUp * 1.05f;
                        head       = at3 + kUp * 1.5f;
                    }
                }
            }
            const float k = cut ? 1.0f : 1.0f - std::exp(-step * 3.2f);
            eye    += (wantEye - eye) * k;
            target += (wantTarget - target) * k;
            glm::vec3 seen = eye;
            {
                RayHit hit;
                if (sim_.Physics().Raycast(head, eye, hit, loco::Layer::Static)) {
                    const glm::vec3 back = eye - head;
                    const float     len  = glm::length(back), free = std::max(glm::distance(head, hit.point) - 0.3f, 0.35f);
                    if (free < len) seen = head + back / len * free + kUp * (0.5f * (len - free) / len);
                }
            }
            char cam[128];
            std::snprintf(cam, sizeof cam, "look:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f", seen.x, seen.y, seen.z, target.x, target.y, target.z);
            dev_.camera = cam;
            break;
        }
        case 51: {  // things picked up: off a pile of crates, off tables, off the floor, off the top of things
            // The places of loco_tests' pickup_lab, each from a fresh level: walked up to, looked at,
            // the key pressed once.
            struct Pick {
                const char* what;
                glm::vec3   at, from;
            };
            const float       x = 9.0f, z = -7.0f;
            static const Pick picks[] = {
                {"pilha: caixote do meio, com outro em cima", {0.20f, 0.555f, 22.0f}, {0.20f, 0.0f, 20.8f}},
                {"pilha: caixote de cima", {-0.04f, 0.92f, 22.0f}, {-0.04f, 0.0f, 20.8f}},
                {"pilha: caixote de baixo, na ponta", {0.44f, 0.19f, 22.0f}, {0.44f, 0.0f, 20.8f}},
                {"mesa de 0,80 m: lata", {x + 0.15f, 0.87f, z}, {x + 0.15f, 0.0f, z + 1.15f}},
                {"mesa de 0,45 m: tijolo", {x - 2.7f, 0.49f, z}, {x - 2.7f, 0.0f, z + 1.1f}},
                {"mesa de 1,12 m: rifle", {x + 3.2f, 1.15f, z}, {x + 3.2f, 0.0f, z + 1.1f}},
                {"chao: bola", {x - 1.5f, 0.12f, z + 1.2f}, {x - 1.5f, 0.0f, z + 2.3f}},
                {"chao: caixote", {x + 2.2f, 0.19f, z + 1.6f}, {x + 2.2f, 0.0f, z + 2.8f}},
                {"em cima: caixote sobre dois barris", {-15.2f, 1.08f, -20.3f}, {-15.2f, 0.0f, -19.1f}},
            };
            constexpr float kEach  = 4.0f;
            constexpr int   kCount = static_cast<int>(sizeof(picks) / sizeof(picks[0]));
            // LOCO_TOUR_PICK=<n>: that one pick alone, and the tour ends with it.
            static const int only = Env("LOCO_TOUR_PICK").empty() ? -1 : std::clamp(static_cast<int>(ParseFloat(Env("LOCO_TOUR_PICK"), 0.0f)), 0, kCount - 1);
            if (only >= 0 && lt >= kEach) {
                se::Application::Get().Close();
                return c;
            }
            const int   n  = only >= 0 ? only : std::min(static_cast<int>(lt / kEach), kCount - 1);
            const float pt = only >= 0 ? lt : lt - static_cast<float>(n) * kEach;
            const Pick&     pk    = picks[n];
            if (n != tourPick_) {
                tourPick_ = n;
                sim_.Reset();
                render_.Rebuild(sim_);
                p           = &sim_.Player();
                tourTarget_ = -1;
                float closest = 0.3f;
                for (int i = 0; i < static_cast<int>(sim_.Props().size()); ++i) {
                    const Prop& q = sim_.Props()[i];
                    if (q.body < 0) continue;
                    const float d = glm::distance(sim_.Physics().GetPose(q.body).pos, pk.at);
                    if (d < closest) closest = d, tourTarget_ = i;
                }
                const glm::vec3 lies = tourTarget_ >= 0 ? sim_.Physics().GetPose(sim_.Props()[tourTarget_].body).pos : pk.at;
                sim_.TeleportPlayer(pk.from, YawOf(Flatten(lies - pk.from)));
                std::printf("## pick %d: %s (frame %d)\n", n, pk.what, frames_);
            }
            // Looked at, as a player does before pressing the key (and kept looked at until taken).
            if (tourTarget_ >= 0 && sim_.Props()[tourTarget_].heldBy < 0 && pt > 0.4f) {
                const glm::vec3 d = sim_.Physics().GetPose(sim_.Props()[tourTarget_].body).pos - sim_.Camera().Position();
                sim_.Camera().SetAngles(YawOf(d), std::atan2(d.y, glm::length(Flatten(d))));
            }
            c.interact = pt >= 0.8f && pt < 0.8f + 1.0f / 60.0f + 1e-4f;
            if (c.interact) std::printf("## pick %d: key (frame %d)\n", n, frames_);
            if (tourTarget_ >= 0 && sim_.Props()[tourTarget_].heldBy >= 0 && tourHeldAt_ != n) {
                tourHeldAt_ = n;
                std::printf("## pick %d: taken (frame %d)\n", n, frames_);
            }
            caption_ = std::string(kSegments[index].caption) + "   |   " + pk.what;
            break;
        }
        case 46: {  // the weapons put away and drawn again, still and on the move
            if (at(0.3f)) spawn(PropLibrary::Rifle(), 0.9f);
            if (at(1.4f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f) || at(1.6f);
            if (at(2.4f)) c.equip = 2;
            struct Beat {
                float       from, to, y;
                bool        walk, crouch;
                int         equip;  // what is wanted in the hands at `from` (-1: no change)
                const char* camera;
                const char* what;
                float       turn = 0.0f;  // rad/s the camera is swung, one way and back every 0.8 s (weapon_draw_holster's turning modes)
            };
            static const Beat beats[] = {
                {3.0f, 5.0f, 0, true, false, 0, "back34", "parado: rifle para as costas"},
                {5.0f, 7.0f, 0, true, false, 2, "back34", "parado: saca o rifle"},
                {7.0f, 9.5f, 1, true, false, 0, "back34", "andando: guarda o rifle"},
                {9.5f, 12.0f, 1, true, false, 2, "back34", "andando: saca o rifle"},
                {12.0f, 14.5f, 1, false, false, 0, "back34", "trotando: guarda o rifle"},
                {14.5f, 17.0f, 1, false, false, 2, "back34", "trotando: saca o rifle"},
                {17.0f, 19.5f, 0, true, true, 0, "back34", "agachado: guarda o rifle"},
                {19.5f, 22.0f, 0, true, true, 2, "back34", "agachado: saca o rifle"},
                {22.0f, 24.0f, 0, true, false, 1, "near", "troca para a pistola"},
                {24.0f, 26.0f, 1, true, false, 0, "near", "andando: pistola no coldre"},
                {26.0f, 28.0f, 1, false, false, 1, "near", "trotando: saca a pistola"},
                {28.0f, 30.0f, 0, true, false, 2, "back34", "troca de volta para o rifle"},
                {30.0f, 32.5f, 1, false, false, 0, "back34", "trotando, camera girando: guarda o rifle", 5.0f},
                {32.5f, 35.0f, 1, false, false, 2, "back34", "trotando, camera girando: saca o rifle", 5.0f},
            };
            for (const Beat& b : beats) {
                if (at(b.from) && b.equip >= 0) c.equip = b.equip;
                if (lt < b.from || lt >= b.to) continue;
                c.move        = {0.0f, b.y};
                c.walk        = b.walk;
                c.lookYaw     = (std::fmod(lt - b.from, 0.8f) < 0.4f ? 1.0f : -1.0f) * b.turn / 60.0f;
                crouchToggle_ = b.crouch;
                dev_.camera   = b.camera;
                caption_      = std::string(kSegments[index].caption) + "   |   " + b.what;
            }
            break;
        }
        case 47: {  // the long gun on its sling: still, walking, jogging, sprinting, turning, crouched; knocked down on it and over
            if (at(0.3f)) spawn(PropLibrary::Rifle(), 0.9f);
            c.interact = at(0.6f);
            if (at(2.0f)) c.equip = 0;
            struct Beat {
                float       from, to, y;
                bool        walk, sprint, crouch;
                const char* camera;
                const char* what;
                float       turn = 0.0f;
            };
            static const Beat beats[] = {
                {3.0f, 6.0f, 0, true, false, false, "back34", "parado"},
                {6.0f, 10.0f, 1, true, false, false, "back34", "andando"},
                {10.0f, 14.0f, 1, false, false, false, "back34", "trotando"},
                {14.0f, 18.0f, 1, false, true, false, "back34", "correndo"},
                {18.0f, 21.0f, 1, false, false, false, "back34", "trotando, camera girando", 5.0f},
                {21.0f, 23.0f, 0, true, false, true, "back34", "agachado"},
                {23.0f, 31.0f, 0, true, false, false, "side", "empurrado de frente: cai de costas em cima do fuzil, levanta"},
                {31.0f, 33.0f, 1, true, false, false, "back34", "andando de novo"},
                {33.0f, 41.0f, 0, true, false, false, "side", "empurrado por tras: cai de brucos, levanta"},
                {41.0f, 44.0f, 1, true, false, false, "back34", "andando de novo"},
            };
            if (at(23.5f)) p->ForceRagdoll(-p->Forward() * 70.0f + kUp * 10.0f);
            if (at(33.5f)) p->ForceRagdoll(p->Forward() * 70.0f + kUp * 10.0f);
            for (const Beat& b : beats) {
                if (lt < b.from || lt >= b.to) continue;
                c.move        = {0.0f, b.y};
                c.walk        = b.walk;
                c.sprint      = b.sprint;
                c.lookYaw     = (std::fmod(lt - b.from, 0.8f) < 0.4f ? 1.0f : -1.0f) * b.turn / 60.0f;
                crouchToggle_ = b.crouch;
                dev_.camera   = b.camera;
                caption_      = std::string(kSegments[index].caption) + "   |   " + b.what;
            }
            break;
        }
        case 48: {  // firing from the hip: the left button alone, never the right
            if (at(0.3f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f) || at(1.6f);
            if (at(1.4f)) spawn(PropLibrary::Rifle(), 0.9f);
            if (at(2.2f)) c.equip = 1;
            if (at(12.0f)) c.equip = 2;
            struct Beat {
                float       from, to, y, pitch;  // pitch: rad/s the camera is tipped (+ up)
                bool        burst;                // the rifle: held down in bursts; the pistol: a shot a tap
                const char* what;
            };
            static const Beat beats[] = {
                {3.0f, 5.0f, 0, 0.0f, false, "pistola, parado: tiros do quadril"},
                {5.0f, 7.0f, 0, -0.30f, false, "pistola: mirando mais para baixo"},
                {7.0f, 9.0f, 0, 0.55f, false, "pistola: mirando para cima"},
                {9.0f, 12.0f, 1, -0.25f, false, "pistola, andando: tiros do quadril"},
                {13.5f, 16.0f, 0, 0.0f, true, "rifle, parado: rajadas do quadril"},
                {16.0f, 18.0f, 0, -0.30f, true, "rifle: mais para baixo"},
                {18.0f, 20.0f, 0, 0.55f, true, "rifle: para cima"},
                {20.0f, 24.0f, 1, -0.25f, true, "rifle, andando: rajadas do quadril"},
            };
            for (const Beat& b : beats) {
                if (lt < b.from || lt >= b.to) continue;
                const float in = lt - b.from;
                c.move      = {0.0f, b.y};
                c.walk      = true;
                c.aim       = false;
                c.lookPitch = b.pitch / 60.0f;
                c.fire      = b.burst ? std::fmod(in, 0.9f) < 0.35f : std::fmod(in, 0.5f) < 0.05f;
                caption_    = std::string(kSegments[index].caption) + "   |   " + b.what;
            }
            break;
        }
        case 49: {  // sharp changes of direction on the move, seen from the game's own camera
            struct Beat {
                float       from, to;
                glm::vec2   move;  // x: right, y: forward (the camera's)
                int         gait;  // 0 walk, 1 jog, 2 sprint
                const char* what;
            };
            static const Beat beats[] = {
                {1.0f, 3.5f, {0, 1}, 0, "andando para frente"},     {3.5f, 6.0f, {0, -1}, 0, "andando: vira 180"},
                {6.0f, 8.0f, {1, 0}, 0, "andando: vira 90 a direita"}, {8.0f, 10.0f, {0, 1}, 0, "andando: vira 90 a esquerda"},
                {10.0f, 12.5f, {0, 1}, 1, "trotando"},              {12.5f, 15.0f, {0, -1}, 1, "trotando: vira 180"},
                {15.0f, 17.0f, {1, 0}, 1, "trotando: vira 90"},     {17.0f, 19.0f, {-1, 0}, 1, "trotando: vira 180"},
                {19.0f, 21.5f, {0, 1}, 2, "correndo"},              {21.5f, 24.0f, {0, -1}, 2, "correndo: vira 180"},
                {24.0f, 26.0f, {1, 0}, 2, "correndo: vira 90"},     {26.0f, 28.0f, {0, 1}, 2, "correndo: vira 90"},
                {28.0f, 30.0f, {0, 0}, 0, "para"},
            };
            for (const Beat& b : beats) {
                if (lt < b.from || lt >= b.to) continue;
                c.move   = b.move;
                c.walk   = b.gait == 0;
                c.sprint = b.gait == 2;
                caption_ = std::string(kSegments[index].caption) + "   |   " + b.what;
            }
            break;
        }
        case 50: {  // both guns carried on the body through starts, stops, turns, dodges, jumps and falls
            if (at(0.3f)) spawn(PropLibrary::Rifle(), 0.9f);
            if (at(1.2f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f) || at(1.5f);
            if (at(2.2f)) c.equip = 0;
            struct Beat {
                float       from, to;
                glm::vec2   move;  // x: right, y: forward (the camera's)
                int         gait;  // 0 walk, 1 jog, 2 sprint
                const char* camera;
                const char* what;
                float       flip = 0.0f, dodge = 0.0f, turn = 0.0f;  // s between turns right round; s between dodges; rad/s camera swing
                bool        crouch = false;
            };
            static const Beat beats[] = {
                {3.0f, 5.0f, {0, 0}, 0, "back34", "parado"},
                {5.0f, 7.0f, {0, 1}, 2, "back34", "arranca correndo"},
                {7.0f, 8.0f, {0, 0}, 0, "back34", "para de golpe"},
                {8.0f, 9.5f, {0, 1}, 2, "back34", "arranca de novo"},
                {9.5f, 14.0f, {0, 1}, 2, "back34", "correndo, vira 180 sem parar", 1.1f},
                {14.0f, 18.0f, {0, 1}, 1, "back34", "trotando, desvia esquerda e direita", 0.0f, 0.5f},
                {18.0f, 21.0f, {0, 1}, 1, "back34", "trotando e pulando"},
                {21.0f, 24.0f, {0, 1}, 1, "back34", "trotando, camera girando", 0.0f, 0.0f, 5.0f},
                {24.0f, 26.0f, {0, 1}, 0, "back34", "agachado, andando", 0.0f, 0.0f, 0.0f, true},
                {26.0f, 34.0f, {0, 0}, 0, "side", "empurrado de frente: cai de costas em cima do fuzil, levanta"},
                {34.0f, 42.0f, {0, 0}, 0, "side", "empurrado por tras: cai de brucos, levanta"},
                {42.0f, 50.0f, {0, 0}, 0, "back34", "empurrado pela esquerda: cai de lado, levanta"},
                {50.0f, 52.0f, {0, 1}, 2, "side", "correndo..."},
                {52.0f, 59.0f, {0, 0}, 0, "side", "derrubado correndo, levanta"},
                {59.0f, 62.0f, {0, 1}, 0, "back34", "andando de novo"},
            };
            if (at(26.5f)) p->ForceRagdoll(-p->Forward() * 70.0f + kUp * 10.0f);
            if (at(34.5f)) p->ForceRagdoll(p->Forward() * 70.0f + kUp * 10.0f);
            if (at(42.5f)) p->ForceRagdoll(glm::cross(kUp, p->Forward()) * -70.0f + kUp * 10.0f);
            if (at(52.0f)) p->ForceRagdoll(-p->Forward() * 110.0f + kUp * 15.0f);
            for (const Beat& b : beats) {
                if (lt < b.from || lt >= b.to) continue;
                const float in = lt - b.from;
                glm::vec2   mv = b.move;
                if (b.flip > 0.0f && std::fmod(in, 2.0f * b.flip) >= b.flip) mv = -mv;
                if (b.dodge > 0.0f) mv = {std::fmod(in, 2.0f * b.dodge) < b.dodge ? 1.0f : -1.0f, 0.4f};
                c.move        = mv;
                c.walk        = b.gait == 0;
                c.sprint      = b.gait == 2;
                c.jump        = lt >= 18.0f && lt < 21.0f && (at(18.4f) || at(19.6f) || at(20.8f));
                c.lookYaw     = (std::fmod(in, 0.8f) < 0.4f ? 1.0f : -1.0f) * b.turn / 60.0f;
                crouchToggle_ = b.crouch;
                dev_.camera   = b.camera;
                caption_      = std::string(kSegments[index].caption) + "   |   " + b.what;
            }
            break;
        }
        case 38:  // into a building's front
            if (lt > 0.5f && lt < 7.0f) pedals(1.0f);
            break;
        case 14:  // jump
            if (lt > 0.4f && lt < 6.2f) pedals(1.0f);
            else if (carSpeed > 0.4f) pedals(-0.8f);
            break;
        case 15:  // pull the driver out
            c.vehicle = at(0.6f);
            if (p->Driving() && lt > 9.5f) pedals(0.7f);
            break;
        case 16:  // people in the road
            if (lt > 0.4f && lt < 4.0f) pedals(0.75f);
            else if (carSpeed > 0.4f) pedals(-1.0f);
            break;
        case 17:  // out of a moving car
            if (lt < 3.6f) pedals(1.0f);
            c.vehicle = at(3.6f);
            break;
        case 0:  // gaits on the track
            if (lt >= 1.0f && lt < 10.0f) c.move = {0.0f, 1.0f};
            c.walk   = lt < 4.0f;
            c.sprint = lt >= 7.0f && lt < 10.0f;
            break;
        case 1:  // crouch, jump
            crouchToggle_ = lt >= 0.5f && lt < 6.0f;
            if ((lt >= 2.0f && lt < 5.0f) || (lt >= 7.0f && lt < 10.6f)) c.move = {0.0f, 1.0f};
            c.jump = at(8.0f);
            break;
        case 2:  // pistol
            if (at(0.3f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f);
            if (at(2.4f)) c.equip = 0;
            if (at(3.6f)) c.equip = 1;
            c.aim = lt >= 5.0f;
            if (lt >= 6.0f && lt < 14.0f) circle(6.0f, 8.0f);
            if (lt >= 14.0f && lt < 17.5f) {
                circle(14.0f, 3.5f);
                c.sprint = true;
            }
            if (lt >= 18.0f && lt < 19.6f) c.fire = taps(0.35f);
            crouchToggle_ = lt >= 19.8f;
            if (lt >= 20.2f && lt < 21.8f) c.move = {std::sin((lt - 20.2f) * 3.9f), 0.0f};
            if (lt >= 20.8f) c.fire = taps(0.4f);
            break;
        case 3:  // the cover wall
            if (at(0.3f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f);
            if (at(2.4f)) sim_.TeleportPlayer({4.8f, 0.0f, -9.75f + 2.3f}, kPi);
            c.aim = lt >= 2.6f;
            if (lt >= 3.2f && lt < 5.6f) c.move = {0.0f, 1.0f};
            if (lt >= 5.6f && lt < 6.6f) c.fire = taps(0.3f);  // blocked: nothing may come out
            if (lt >= 6.6f && lt < 8.2f) c.move = {0.0f, -1.0f};
            break;
        case 4:  // rifle
            if (at(0.3f)) spawn(PropLibrary::Rifle(), 0.9f);
            c.interact = at(0.6f);
            c.aim      = (lt >= 2.6f && lt < 12.0f) || lt >= 18.0f;
            if (lt >= 3.5f && lt < 9.5f) {
                circle(3.5f, 6.0f);
                c.sprint = lt >= 6.5f;
            }
            if (lt >= 10.2f && lt < 11.6f) c.fire = true;
            if (lt >= 12.6f && lt < 14.6f) {
                c.move   = {0.0f, 1.0f};
                c.sprint = true;
            }
            crouchToggle_ = lt >= 15.4f;  // crouched with it lowered, then aiming
            if (lt >= 19.4f) c.fire = taps(0.4f);
            break;
        case 28: {  // walking and crouch-walking with each weapon, low and up
            if (at(0.3f)) spawn(PropLibrary::Rifle(), 0.9f);
            if (at(1.9f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f) || at(2.1f);
            if (at(3.0f)) c.equip = 2;
            if (at(15.8f)) c.equip = 1;
            struct Beat {
                float       from, to, x, y;
                bool        aim, crouch;
                const char* what;
            };
            static const Beat beats[] = {{4.2f, 6.7f, 0, 1, false, false, "rifle baixo, andando"},          {6.9f, 9.4f, 0, -1, true, false, "rifle mirando, andando de costas"},
                                         {9.6f, 12.7f, 0, 1, false, true, "rifle baixo, agachado andando"}, {12.9f, 15.4f, 0, -1, true, true, "rifle mirando, agachado"},
                                         {17.0f, 19.5f, 0, 1, false, false, "pistola baixa, andando"},      {19.7f, 22.2f, 0, -1, true, false, "pistola mirando, andando"},
                                         {22.4f, 25.5f, 0, 1, true, true, "pistola mirando, agachado"},     {25.7f, 28.5f, 1, 0, true, false, "pistola mirando, de lado"}};
            c.walk = true;
            for (const Beat& b : beats) {
                if (lt < b.from || lt >= b.to) continue;
                c.move        = {b.x * (lt < (b.from + b.to) * 0.5f ? 1.0f : -1.0f), b.y};
                c.aim         = b.aim;
                crouchToggle_ = b.crouch;
                caption_      = std::string(kSegments[index].caption) + "   |   " + b.what;
            }
            if (lt >= 15.4f && lt < 17.0f) crouchToggle_ = false;
            break;
        }
        case 29: {  // unaimed: how each weapon is held and how it moves with the body
            if (at(0.3f)) spawn(PropLibrary::Rifle(), 0.9f);
            if (at(1.4f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f) || at(1.6f);
            if (at(2.4f)) c.equip = 2;
            if (at(19.0f)) c.equip = 1;
            struct Beat {
                float       from, to, x, y;
                bool        walk;
                const char* what;
            };
            static const Beat beats[] = {{2.4f, 6.0f, 0, 0, true, "rifle parado, sem mirar"},  {6.0f, 8.5f, 0, 1, true, "rifle andando"},
                                         {8.5f, 9.5f, 0, 0, true, "parando: a arma segue o embalo"}, {9.5f, 11.5f, 0, -1, true, "andando de costas"},
                                         {11.5f, 13.5f, 0, 1, false, "rifle correndo"},           {13.5f, 14.5f, 0, 0, false, "freando"},
                                         {14.5f, 16.0f, 1, 0, false, "correndo de lado"},         {16.0f, 17.5f, -1, 0, false, "correndo para o outro lado"},
                                         {19.0f, 21.5f, 0, 0, true, "pistola parada"},            {21.5f, 23.5f, 0, -1, true, "pistola andando"},
                                         {23.5f, 26.0f, 0, 1, false, "pistola correndo"},     {26.5f, 29.0f, 0, 0, true, "atirando sem mirar: sobe e atira"},
                                         {29.0f, 31.5f, 0, 1, true, "volta para o lado e anda"}};
            for (const Beat& b : beats) {
                if (lt < b.from || lt >= b.to) continue;
                c.move   = {b.x, b.y};
                c.walk   = b.walk;
                caption_ = std::string(kSegments[index].caption) + "   |   " + b.what;
            }
            if (lt >= 26.8f && lt < 28.4f) c.fire = taps(0.5f);
            // Close on the hand while each weapon is held still.
            dev_.camera = (lt >= 3.4f && lt < 6.0f) || (lt >= 19.6f && lt < 21.5f) ? "near" : "front34";
            break;
        }
        case 30: {  // close on the hands while each weapon is held, aimed and fired
            if (at(0.3f)) spawn(PropLibrary::Rifle(), 0.9f);
            if (at(1.4f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f) || at(1.6f);
            if (at(2.4f)) c.equip = 2;
            if (at(16.0f)) c.equip = 1;
            struct Shot {
                float       from, to;
                const char* camera;
                bool        aim, fire;
                const char* what;
            };
            static const Shot shots[] = {{2.4f, 4.8f, "handr", false, false, "rifle: mão direita no grip, dedo fora do gatilho"},
                                         {4.8f, 7.0f, "handl", false, false, "rifle: mão esquerda por baixo do guarda-mão"},
                                         {7.0f, 8.6f, "profile", false, false, "rifle: ponta sem mirar"},
                                         {8.6f, 11.0f, "handr", true, false, "rifle mirando: dedo no gatilho"},
                                         {11.0f, 13.0f, "handr", true, true, "rifle atirando: o dedo puxa"},
                                         {13.0f, 16.0f, "front34", true, true, "rifle atirando: ombros e tronco"},
                                         {17.0f, 19.0f, "handr", true, false, "pistola mirando: dedo no gatilho"},
                                         {19.0f, 21.0f, "handr", true, true, "pistola atirando: o dedo puxa"},
                                         {21.0f, 23.5f, "front34", true, true, "pistola atirando: ombros e tronco"},
                                         {23.5f, 25.0f, "front34", false, false, "abaixa"},
                                         {25.0f, 27.0f, "front34", false, true, "atirando sem mirar: sobe e atira"}};
            dev_.camera = "front34";
            for (const Shot& s : shots) {
                if (lt < s.from || lt >= s.to) continue;
                dev_.camera = s.camera;
                c.aim       = s.aim;
                c.fire      = s.fire && std::fmod(lt - s.from, 0.6f) < 0.1f;
                caption_    = std::string(kSegments[index].caption) + "   |   " + s.what;
            }
            break;
        }
        case 93: {  // cover: Q at the cover row's walls
            struct Beat {
                float       from;
                const char* what;
            };
            static const Beat beats[] = {{0.0f, "rifle, de frente para uma parede de 2,2 m"},
                                         {1.5f, "Q: costas na parede"},
                                         {3.0f, "ao longo dela, até a quina"},
                                         {5.0f, "mirar: sai pela quina e atira"},
                                         {7.5f, "soltou: volta para trás dela"},
                                         {9.0f, "para o outro lado"},
                                         {11.0f, "Q de novo: sai"},
                                         {13.5f, "parede de 1,2 m: agachado atrás dela"},
                                         {18.5f, "mirar: levanta e atira por cima"},
                                         {22.5f, "às cegas: só a arma por cima"},
                                         {25.5f, "pulo: por cima dela"},
                                         {30.0f, "pistola, parede de 1,6 m"},
                                         {33.5f, "sai pela quina com a pistola"},
                                         {36.5f, "analógico para trás: sai andando"}};
            const char* what = beats[0].what;
            for (const Beat& b : beats) {
                if (lt >= b.from) what = b.what;
            }
            caption_ = std::string(kSegments[index].caption) + "   |   " + what;
            auto to  = [&](const char* marker) {
                sim_.TeleportPlayerTo(marker);
                sim_.Camera().SetAngles(kPi, -0.12f);
            };
            if (at(0.05f)) to("cover2_2");
            if (at(12.0f)) to("cover1_2");
            if (at(28.0f)) {
                to("cover1_6");
                sim_.GiveWeapon(*p, WeaponModel::Pistol, true);
            }
            c.cover = at(1.5f) || at(11.0f) || at(13.5f) || at(30.0f);
            if ((lt >= 3.0f && lt < 4.2f) || (lt >= 14.5f && lt < 15.6f) || (lt >= 31.5f && lt < 32.6f)) c.move = {1.0f, 0.0f};
            if ((lt >= 9.0f && lt < 10.4f) || (lt >= 16.2f && lt < 17.6f)) c.move = {-1.0f, 0.0f};
            c.aim       = (lt >= 5.0f && lt < 7.5f) || (lt >= 18.5f && lt < 21.0f) || (lt >= 22.5f && lt < 25.0f) || (lt >= 33.5f && lt < 35.5f);
            c.blindFire = lt >= 22.5f && lt < 25.0f;
            if ((lt >= 6.0f && lt < 7.2f) || (lt >= 19.5f && lt < 20.7f) || (lt >= 23.3f && lt < 24.7f) || (lt >= 34.3f && lt < 35.3f)) c.fire = taps(0.4f);
            c.jump = at(25.5f);
            if (lt >= 36.5f && lt < 38.0f) c.move = {0.0f, -1.0f};
            break;
        }
        case 86: {  // each weapon model in the hand, aimed and fired, 10 s each
            static const std::string only   = Env("LOCO_TOUR_WEAPON");
            const std::vector<WeaponModel> models = only.empty() ? Weapons::All() : std::vector<WeaponModel>{Weapons::FromId(only)};
            constexpr float                kEach  = 10.0f;
            const int                      slot   = static_cast<int>(lt / kEach);
            if (slot >= static_cast<int>(models.size()) || models[0] == WeaponModel::None) {
                se::Application::Get().Close();
                return c;
            }
            const WeaponModel model = models[static_cast<size_t>(slot)];
            const float       st    = lt - kEach * static_cast<float>(slot);
            if (tourPick_ != slot) {
                tourPick_ = slot;
                sim_.GiveWeapon(*p, model, true);
            }
            const bool longGun = PropLibrary::Weapon(model).weapon.kind == WeaponKind::Rifle;
            struct Shot {
                float       from;
                const char* camera;
                bool        aim, fire;
                const char* what;
            };
            const Shot shots[] = {{0.0f, "grip", false, false, "na mão, sem mirar: a mão direita fecha no cabo"},
                                  {2.6f, longGun ? "handl" : "handr", false, false, longGun ? "a mão esquerda sob o guarda-mão" : "os dedos em volta do cabo"},
                                  {4.4f, "grip", true, false, "mirando: o dedo no gatilho"},
                                  {6.4f, "grip", true, true, "atirando: o tiro sai da boca do cano"},
                                  {8.4f, "front34", true, true, "atirando: ombros e tronco"}};
            for (const Shot& s : shots) {
                if (st < s.from) continue;
                dev_.camera = s.camera;
                c.aim       = s.aim;
                c.fire      = s.fire && std::fmod(st - s.from, 0.5f) < 0.1f;
                caption_    = std::string(kSegments[index].caption) + "   |   " + Weapons::Name(model) + ": " + s.what;
            }
            break;
        }
        case 5:  // a can in the left hand, the pistol in the right
            if (at(0.3f)) spawn(PropLibrary::Can(), 0.9f);
            if (at(1.9f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.5f) || at(2.1f);
            c.aim      = lt >= 4.0f;
            if (lt >= 5.0f && lt < 8.0f) c.move = {std::sin((lt - 5.0f) * 2.1f), 0.0f};
            if (lt >= 8.0f && lt < 9.4f) c.fire = taps(0.35f);
            crouchToggle_ = lt >= 9.6f;
            if (lt >= 10.0f && lt < 11.4f) c.move = {0.0f, -1.0f};
            if (lt >= 11.4f) c.fire = taps(0.4f);
            break;
        case 6:  // crate
            if (at(0.3f)) spawn(PropLibrary::Crate(), 0.19f, 0.7f);
            c.interact = at(0.8f);
            if (lt >= 3.0f && lt < 6.2f) c.move = {0.0f, 1.0f};
            c.throwItem = at(7.2f);
            break;
        case 7:  // the range, seen through the game's camera
            if (at(0.3f)) spawn(PropLibrary::Pistol(), 0.9f);
            c.interact = at(0.6f);
            if (at(2.3f)) {
                // The crosshair is the camera's, and the camera sits over the right shoulder.
                sim_.TeleportPlayer({-12.8f - sim_.Camera().tuning.aimShoulder, 0.0f, -7.0f}, kPi);
                sim_.Camera().SetAngles(kPi, -0.03f);
            }
            c.aim = lt >= 2.8f;
            if (lt >= 3.6f && lt < 6.6f) c.fire = taps(0.45f);
            if (lt >= 7.0f && lt < 8.0f) c.lookYaw = -std::atan(1.7f / 15.0f) / 60.0f;  // on to the second one
            if (lt >= 8.4f && lt < 12.0f) c.fire = taps(0.45f);
            break;
        case 59:
        case 60: {  // turning on the move: the stick swung about and across, as turn_on_the_move does
            struct Beat {
                float       from;
                glm::vec2   move;  // x: right, y: forward (the camera's)
                bool        walk, sprint;
                const char* what;
            };
            static const Beat kBeats[] = {
                {0.0f, {0.0f, 1.0f}, false, false, "trotando para frente"},
                {2.2f, {0.0f, -1.0f}, false, false, "meia-volta trotando: freia na hora, clip so posa o corpo"},
                {4.0f, {0.0f, 0.0f}, false, false, "parado"},
                {4.8f, {0.0f, 1.0f}, false, true, "correndo (sprint)"},
                {7.3f, {0.0f, -1.0f}, false, true, "meia-volta correndo"},
                {9.5f, {0.0f, 0.0f}, false, false, "parado"},
                {10.3f, {0.0f, 1.0f}, true, false, "andando"},
                {12.3f, {0.0f, -1.0f}, true, false, "meia-volta andando"},
                {14.3f, {0.0f, 0.0f}, false, false, "parado"},
                {15.0f, {0.0f, 1.0f}, false, false, "trotando"},
                {17.0f, {1.0f, 0.0f}, false, false, "90 graus a direita: sem clip, dobra no passo"},
                {18.5f, {0.0f, 1.0f}, false, false, "90 graus a esquerda"},
                {20.0f, {0.0f, 0.0f}, false, false, "parado"},
                {21.0f, {0.0f, 1.0f}, false, false, "trotando"},
                {23.0f, {0.0f, -1.0f}, false, false, "meia-volta..."},
                {23.4f, {1.0f, 0.0f}, false, false, "...e o stick para a direita no meio dela: o giro cede na hora"},
                {25.0f, {0.0f, 0.0f}, false, false, "parado"},
            };
            const Beat* b = &kBeats[0];
            for (const Beat& k : kBeats)
                if (lt >= k.from) b = &k;
            c.move   = b->move;
            c.walk   = b->walk;
            c.sprint = b->sprint;
            for (const Beat& k : kBeats) {
                if (at(k.from)) {
                    shoveText_  = k.what;
                    shoveUntil_ = t + 2.0f;
                }
            }
            break;
        }
        case 63:
        case 64: {  // aiming a rifle and strafing as a player does (aim_player): the legs
            if (at(0.3f)) spawn(PropLibrary::Rifle(), 0.9f);
            c.interact = at(0.6f);
            struct Beat {
                float       from;
                int         kind;  // 0 still, 1 a/d held (x), 2 a/d swapped, 3 stick round, 4 w+a / s+a swapped
                float       x;     // (1) the side; (1) + camera degrees a second
                float       turn;
                bool        run;
                const char* what;
            };
            static const Beat kBeats[] = {
                {0.0f, 0, 0.0f, 0.0f, false, "pega o rifle"},
                {2.0f, 1, -1.0f, 0.0f, false, "mirando: A segurado"},
                {5.0f, 1, 1.0f, 0.0f, false, "mirando: D segurado"},
                {8.0f, 2, 0.0f, 0.0f, false, "mirando: A e D trocados a cada 0.5 s"},
                {12.0f, 3, 0.0f, 0.0f, false, "mirando: direcional dando a volta (90 graus/s)"},
                {16.0f, 1, -1.0f, 60.0f, false, "mirando: A segurado, camera girando 60 graus/s"},
                {20.0f, 4, 0.0f, 0.0f, false, "mirando: W+A e S+A trocados a cada 0.6 s"},
                {24.0f, 2, 0.0f, 0.0f, true, "mirando com corrida: A e D a cada 0.5 s"},
                {28.0f, 0, 0.0f, 0.0f, false, "parado"},
            };
            const int   n = static_cast<int>(sizeof(kBeats) / sizeof(kBeats[0]));
            const Beat* b = &kBeats[0];
            for (int i = 0; i < n; ++i)
                if (lt >= kBeats[i].from) b = &kBeats[i];
            const float in = lt - b->from;
            if (b->kind == 1) c.move = {b->x, 0.0f}, c.lookYaw = Radians(b->turn) / 60.0f;
            if (b->kind == 2) c.move = {static_cast<int>(in / 0.5f) % 2 == 0 ? -1.0f : 1.0f, 0.0f};
            if (b->kind == 3) c.move = {std::sin(Radians(90.0f) * in), std::cos(Radians(90.0f) * in)};
            if (b->kind == 4) c.move = {-0.707f, static_cast<int>(in / 0.6f) % 2 == 0 ? 0.707f : -0.707f};
            c.aim    = lt >= 1.6f;
            c.sprint = b->run;
            for (int i = 0; i < n; ++i) {
                if (at(kBeats[i].from)) {
                    shoveText_  = kBeats[i].what;
                    shoveUntil_ = t + 3.0f;
                }
            }
            break;
        }
        case 61:
        case 62: {  // motion matching as a player plays it: the camera going round, the keys mashed
            struct Beat {
                float       from;
                int         kind;   // 0 still, 1 the stick held, 2 a and d swapped, 3 w+a and w+d swapped
                glm::vec2   move;   // (1) x: right, y: forward (the camera's)
                int         gait;   // 0 walk, 1 jog, 2 sprint
                float       every;  // (2, 3) s between swaps; (1) degrees a second the camera turns
                const char* what;
            };
            static const Beat kCircles[] = {
                {0.0f, 1, {0.0f, 1.0f}, 1, 0.0f, "trotando para frente"},
                {1.5f, 1, {0.0f, 1.0f}, 1, 90.0f, "trotando, camera girando 90 graus/s: o passo curva junto"},
                {9.0f, 0, {}, 1, 0.0f, "parado"},
                {10.0f, 1, {0.0f, 1.0f}, 0, -120.0f, "andando, camera girando 120 graus/s para o outro lado"},
                {17.5f, 0, {}, 1, 0.0f, "parado"},
                {18.5f, 1, {0.0f, 1.0f}, 2, 60.0f, "correndo (sprint), camera 60 graus/s"},
                {23.5f, 1, {0.0f, 1.0f}, 2, 120.0f, "correndo, camera 120 graus/s"},
                {28.5f, 0, {}, 1, 0.0f, "parado"},
            };
            static const Beat kMashed[] = {
                {0.0f, 1, {-1.0f, 0.0f}, 1, 0.0f, "trotando para a esquerda"},
                {1.0f, 2, {}, 1, 0.45f, "A e D trocados a cada 0.45 s, trotando"},
                {8.0f, 0, {}, 1, 0.0f, "parado"},
                {9.0f, 2, {}, 2, 0.8f, "A e D a cada 0.8 s, correndo (sprint)"},
                {16.5f, 0, {}, 1, 0.0f, "parado"},
                {17.5f, 3, {}, 1, 0.4f, "W+A e W+D trocados a cada 0.4 s"},
                {23.5f, 0, {}, 1, 0.0f, "parado"},
                {24.5f, 2, {}, 1, 0.25f, "A e D martelados a cada 0.25 s"},
                {30.0f, 0, {}, 1, 0.0f, "parado"},
            };
            const Beat* beats = index == 61 ? kCircles : kMashed;
            const int   n     = index == 61 ? static_cast<int>(sizeof(kCircles) / sizeof(kCircles[0])) : static_cast<int>(sizeof(kMashed) / sizeof(kMashed[0]));
            const Beat* b     = &beats[0];
            for (int i = 0; i < n; ++i)
                if (lt >= beats[i].from) b = &beats[i];
            const int k = static_cast<int>((lt - b->from) / std::max(b->every, 1e-3f));
            if (b->kind == 1) c.move = b->move, c.lookYaw = Radians(b->every) / 60.0f;
            if (b->kind == 2) c.move = {k % 2 == 0 ? 1.0f : -1.0f, 0.0f};
            if (b->kind == 3) c.move = {k % 2 == 0 ? 0.707f : -0.707f, 0.707f};
            c.walk   = b->kind != 0 && b->gait == 0;
            c.sprint = b->kind != 0 && b->gait == 2;
            for (int i = 0; i < n; ++i) {
                if (at(beats[i].from)) {
                    shoveText_  = beats[i].what;
                    shoveUntil_ = t + 3.0f;
                }
            }
            break;
        }
        case 52:  // let go with the crate in both hands
        case 53:  // a crate in the way of the step
        case 54:  // a wide step, then squared up
        case 55:  // a hard shove from the side
        case 56:  // onto a waist-high crate
        case 57:    // knocked down, a crate beside it, up without shoving it
        case 58: {  // a step wider than the leg reaches
            // A shove on the chest straight from the code (as the checks give it), shown as an arrow.
            auto shove = [&](const glm::vec3& dir, float impulse, const char* what) {
                const glm::vec3 chest = p->ChestWorld();
                p->Push(Ragdoll::Torso, dir * impulse, chest);
                shoveTo_    = chest - dir * 0.15f;
                shoveFrom_  = shoveTo_ - dir * (0.4f + impulse / 60.0f);
                arrowUntil_ = t + 1.0f;
                char buf[160];
                std::snprintf(buf, sizeof buf, "%s (%.0f N.s)", what, impulse);
                shoveText_  = buf;
                shoveUntil_ = t + 3.0f;
            };
            const glm::vec3 fwd = p->Forward(), left = glm::normalize(glm::cross(kUp, fwd));
            if (index == 52) {
                if (at(0.3f)) spawn(PropLibrary::Crate(), 0.19f, 0.7f);
                c.interact = at(0.8f);
                if (at(3.5f)) shove(fwd, 15.0f, "empurrao por tras, carregando");
            } else if (index == 53) {
                if (at(0.3f)) sim_.AddProp(PropLibrary::Crate(), {p->Position() + fwd * 0.55f + kUp * 0.19f, YawQuat(p->Yaw())});
                if (at(1.5f)) shove(fwd, 30.0f, "empurrao por tras, caixote na frente");
            } else if (index == 54) {
                if (at(1.0f)) {
                    p->Push(Ragdoll::Torso, fwd * 0.001f, p->ChestWorld());
                    p->Body().TestStep(kLeft, glm::vec3(0.0f, 0.0f, 0.40f));
                    shoveText_  = "pe esquerdo 0.40 m a frente (forcado)";
                    shoveUntil_ = t + 3.0f;
                }
            } else if (index == 55) {
                if (at(1.0f)) shove(left, 75.0f, "empurrao forte da direita");
            } else if (index == 56) {
                if (at(0.3f)) spawn(PropLibrary::BigCrate(), 0.45f, 0.65f);
                if (at(1.5f)) shove(fwd, 80.0f, "empurrao por tras, caixa alta na frente");
            } else if (index == 58) {
                if (at(1.0f)) {
                    p->Push(Ragdoll::Torso, fwd * 0.001f, p->ChestWorld());
                    p->Body().TestStep(kLeft, glm::vec3(0.28f, 0.0f, 0.0f));
                    shoveText_  = "passo largo para a esquerda (forcado)";
                    shoveUntil_ = t + 3.0f;
                }
            } else if (index == 57) {
                if (at(1.0f)) {
                    p->ForceRagdoll(fwd * 70.0f + kUp * 10.0f);
                    shoveText_  = "derrubado por tras";
                    shoveUntil_ = t + 3.0f;
                }
                if (at(4.5f) && p->GetRagdoll().Simulated()) {
                    // Beside the hips, on the side with more room from the limbs.
                    const Ragdoll&  rd   = p->GetRagdoll();
                    const glm::vec3 hips = rd.PartPose(Ragdoll::Pelvis).pos;
                    glm::vec3       best(0.0f);
                    float           room = -1.0f;
                    for (float sd : {1.0f, -1.0f}) {
                        const glm::vec3 spot  = glm::vec3(hips.x, 0.0f, hips.z) + left * (0.45f * sd);
                        float           close = 1e9f;
                        for (int k = 0; k < Ragdoll::PartCount; ++k) {
                            const glm::vec3 q = rd.PartPose(k).pos;
                            close             = std::min(close, glm::length(glm::vec3(q.x, 0.0f, q.z) - spot));
                        }
                        if (close > room) room = close, best = spot;
                    }
                    sim_.AddProp(PropLibrary::Crate(), {best + kUp * (p->Position().y + 0.19f), kQuatIdentity});
                    shoveText_  = "caixote posto ao lado do corpo";
                    shoveUntil_ = t + 3.0f;
                }
            }
            break;
        }
        case 65: {  // knocked onto its back, then face down: the get-up for how it lies
            // (Past saving, as the check gives it: 1.8 x the audit's 1.05 m/s forward limit x the mass.)
            const float     impulse = 1.8f * 1.05f * p->GetRagdoll().TotalMass();
            const glm::vec3 fwd     = p->Forward(), chest = p->ChestWorld();
            for (const auto& [when, sign, what] : {std::tuple{1.0f, -1.0f, "derrubado de costas"}, std::tuple{8.5f, 1.0f, "derrubado de brucos"}}) {
                if (!at(when)) continue;
                const glm::vec3 dir = fwd * sign;
                p->Push(Ragdoll::Torso, dir * impulse, chest);
                shoveTo_    = chest - dir * 0.15f;
                shoveFrom_  = shoveTo_ - dir * 0.9f;
                arrowUntil_ = t + 1.0f;
                shoveText_  = what;
                shoveUntil_ = t + 3.0f;
            }
            // Which get-up it chose, once it has.
            if (p->State() == BodyState::GetUp && !p->Debug().getUpClip.empty() && shoveUntil_ < t) {
                shoveText_  = "levantando: " + p->Debug().getUpClip;
                shoveUntil_ = t + 0.5f;
            }
            break;
        }
        case 72: {  // a stagger; the same shove with staggering off; one from the front
            struct Beat {
                float       at, sign;
                bool        stagger;
                const char* what;
            };
            static const Beat kBeats[] = {{1.0f, 1.0f, true, "empurrao forte por tras: cambaleia"},
                                          {13.0f, 1.0f, false, "o mesmo empurrao sem cambaleio (como era)"},
                                          {24.0f, -1.0f, true, "empurrao forte pela frente: bracos giram"}};
            for (const Beat& b : kBeats) {
                if (!at(b.at)) continue;
                const glm::vec3 dir = p->Forward() * b.sign, chest = p->ChestWorld();
                p->Body().tuning.stagger = b.stagger;
                p->Push(Ragdoll::Torso, dir * 110.0f, chest);
                shoveTo_    = chest - dir * 0.15f;
                shoveFrom_  = shoveTo_ - dir * 2.2f;
                arrowUntil_ = t + 1.0f;
                char buf[160];
                std::snprintf(buf, sizeof buf, "%s (110 N.s)", b.what);
                shoveText_  = buf;
                shoveUntil_ = t + 3.5f;
            }
            // How it is going: the steps, the stagger and the legs' strength left.
            if (p->State() == BodyState::Ragdoll && p->Body().Mode() == BodyMode::Balance && p->Body().State().stagger > 0.0f && shoveUntil_ < t + 0.2f) {
                const auto& st = p->Body().State();
                char        buf[160];
                std::snprintf(buf, sizeof buf, "cambaleio %.2f | passo %d | forca das pernas %.0f%%", st.stagger, st.staggerSteps, st.legStrength * 100.0f);
                shoveText_  = buf;
                shoveUntil_ = t + 0.2f;
            }
            if (lt > 35.0f) p->Body().tuning.stagger = true;
            break;
        }
        case 73: {  // hands catch a fall; the same with the old arms; onto a table-high crate
            ActiveBodyTuning&             T = p->Body().tuning;
            static const ActiveBodyTuning kNow;  // the arms as they are
            auto arms = [&](bool now) {
                T.armHold       = now ? kNow.armHold : false;
                T.armGive       = now ? kNow.armGive : 1000.0f;
                T.armFloor      = now ? kNow.armFloor : 0.5f;
                T.catchAhead    = now ? kNow.catchAhead : 0.22f;
                T.catchShoulder = now ? kNow.catchShoulder : 0.25f;
                T.palmGap       = now ? kNow.palmGap : -1.0f;
                T.palmTime      = now ? kNow.palmTime : 0.0f;
            };
            const float past = 1.8f * 1.05f * p->GetRagdoll().TotalMass();  // past what steps can save
            struct Beat {
                float       at;
                bool        now, crate;
                const char* what;
            };
            static const Beat kBeats[] = {{1.0f, true, false, "empurrao por tras: maos aparam"},
                                          {10.0f, false, false, "o mesmo com os bracos de antes"},
                                          {19.0f, true, true, "sobre um caixote"}};
            for (const Beat& b : kBeats) {
                if (b.crate && at(b.at - 0.6f)) {
                    PropDef crate      = PropLibrary::BigCrate();
                    crate.shape.half.y = 0.38f;
                    sim_.AddProp(crate, {p->Position() + p->Forward() * 0.9f + kUp * crate.shape.half.y, YawQuat(p->Yaw())});
                }
                if (!at(b.at)) continue;
                arms(b.now);
                const glm::vec3 dir = p->Forward(), chest = p->ChestWorld();
                p->Push(Ragdoll::Torso, dir * past, chest);
                shoveTo_    = chest - dir * 0.15f;
                shoveFrom_  = shoveTo_ - dir * 2.2f;
                arrowUntil_ = t + 1.0f;
                char buf[160];
                std::snprintf(buf, sizeof buf, "%s (%.0f N.s)", b.what, past);
                shoveText_  = buf;
                shoveUntil_ = t + 1.2f;
            }
            // The arms on the ground: how much of their strength is left, and the palms.
            if (p->State() == BodyState::Ragdoll && p->Body().Mode() == BodyMode::Fall && shoveUntil_ < t + 0.2f) {
                const auto& st = p->Body().State();
                char        buf[160];
                std::snprintf(buf, sizeof buf, "caindo | braco E %.0f%% D %.0f%% | palma E %.0f%% D %.0f%%", st.armStrength[0] * 100.0f, st.armStrength[1] * 100.0f,
                              st.palmOn[0] * 100.0f, st.palmOn[1] * 100.0f);
                shoveText_  = buf;
                shoveUntil_ = t + 0.6f;
            }
            if (lt > 27.0f) arms(true);
            break;
        }
        case 74: {  // blows covered by an elbow: a thrown ball, each side, an arm; uncovered; a hard shove
            ActiveBodyTuning& T = p->Body().tuning;
            if (at(1.0f)) throwAt(thing("medball", 3.0f, {0.90f, 0.50f, 0.10f}, 0.12f), Ragdoll::Torso, 180.0f, 5.0f, "bola medicinal no peito");  // (at 8 m/s it takes the feet)
            struct Beat {
                float       at, lat, impulse;  // lat: m to the character's left of the chest's middle
                int         part;
                bool        cover;
                const char* what;
            };
            static const Beat kBeats[] = {{5.0f, 0.12f, 20.0f, Ragdoll::Torso, true, "golpe no lado esquerdo do peito"},
                                          {9.0f, -0.12f, 20.0f, Ragdoll::Torso, true, "golpe no lado direito do peito"},
                                          {13.0f, 0.0f, 20.0f, Ragdoll::UpperArmL, true, "golpe no braco esquerdo: o direito sobe"},
                                          {17.0f, 0.0f, 20.0f, Ragdoll::Torso, false, "o mesmo golpe no meio sem cobrir (como era)"},
                                          {21.0f, 0.0f, 55.0f, Ragdoll::Torso, true, "empurrao forte por tras: bracos abrem para o equilibrio"}};
            for (const Beat& b : kBeats) {
                if (!at(b.at)) continue;
                T.hitFlexOn             = b.cover;
                const glm::vec3 fwd     = p->Forward(), left = glm::normalize(glm::cross(kUp, fwd));
                const bool      onArm   = b.part == Ragdoll::UpperArmL;
                const bool      behind  = b.impulse > 30.0f;  // the hard one from behind: kept on its feet (55 N s from the front is not)
                const glm::vec3 dir     = onArm ? -left : behind ? fwd : -fwd;
                const glm::vec3 point   = onArm ? p->GetRagdoll().PartPose(b.part).pos : p->ChestWorld() + left * b.lat - dir * 0.1f;
                p->Push(b.part, dir * b.impulse, point);
                shoveTo_    = point - dir * 0.1f;
                shoveFrom_  = shoveTo_ - dir * (b.impulse > 30.0f ? 2.2f : 1.4f);
                arrowUntil_ = t + 1.0f;
                char buf[160];
                std::snprintf(buf, sizeof buf, "%s (%.0f N.s)", b.what, b.impulse);
                shoveText_  = buf;
                shoveUntil_ = t + 1.0f;
            }
            // How far each arm has come in to cover.
            const auto& st = p->Body().State();
            if (p->State() == BodyState::Ragdoll && std::max(st.hitFlex[0], st.hitFlex[1]) > 0.0f && shoveUntil_ < t + 0.2f) {
                char buf[160];
                std::snprintf(buf, sizeof buf, "cobrindo | braco E %.0f%% D %.0f%%", st.hitFlex[0] * 100.0f, st.hitFlex[1] * 100.0f);
                shoveText_  = buf;
                shoveUntil_ = t + 0.4f;
            }
            if (lt > 25.0f) T.hitFlexOn = true;
            break;
        }
        case 77: {  // the water lab on foot
            // A splash as it happens: how fast it went in and how heavy.
            for (const SimEvent& e : sim_.Events()) {
                if (e.type != SimEvent::Splash || e.b.z > 0.5f) continue;
                char buf[120];
                std::snprintf(buf, sizeof buf, "splash: entrou a %.1f m/s, %.0f kg", e.value, e.b.y);
                shoveText_  = buf;
                shoveUntil_ = t + 1.6f;
            }
            // Into the sea from the beach, on and on: the deeper, the slower, until there is no bottom
            // to stand on; then treading water, the head out.
            if (lt < 16.0f) c.move = {0.0f, 1.0f};
            // Off the end of the tower's board: 6.6 m over the blue hole's 40 m of water.
            if (at(21.0f)) {
                sim_.TeleportPlayerTo("agua_torre");
                p           = &sim_.Player();
                dev_.camera = "look:-7,4.5,31,-20,2.5,37";
            }
            if (lt > 22.5f && lt < 23.5f) c.move = {0.0f, 1.0f};
            // From the end of the pier, things thrown in one by one: what floats, how deep, what sinks.
            if (at(32.0f)) {
                sim_.TeleportPlayerTo("agua_pier");
                p           = &sim_.Player();
                dev_.camera = "look:9,3,25,15.5,0,31";
            }
            auto block = [](const char* name, const glm::vec3& half, float mass, const glm::vec3& color) {
                PropDef d;
                d.name = name, d.shape.type = ShapeDesc::Box, d.shape.half = half, d.mass = mass, d.color = color;
                return d;
            };
            struct Throw {
                float       at, dx;
                PropDef     def;
                const char* what;
            };
            const Throw kThrows[] = {
                {33.5f, -2.0f, PropLibrary::Crate(), "caixote de 9 kg: boia alto, 15% embaixo"},
                {35.5f, 0.0f, block("plank", {1.5f, 0.025f, 0.12f}, 9.0f, {0.66f, 0.52f, 0.34f}), "tabua de pinho: deita na agua"},
                {37.5f, 2.0f, PropLibrary::Brick(), "tijolo: afunda"},
                {39.5f, -1.0f, block("steel_block", {0.12f, 0.12f, 0.12f}, 108.0f, {0.45f, 0.46f, 0.48f}), "bloco de aco de 108 kg: afunda a 5 m/s"},
                {41.5f, 1.0f, PropLibrary::Barrel(), "barril vazio: boia deitado"},
                {43.5f, 3.0f, PropLibrary::Ball(), "bola: quase toda fora d'agua"},
            };
            for (const Throw& th : kThrows) {
                if (!at(th.at)) continue;
                sim_.Launch(th.def, {15.5f + 0.3f * th.dx, 2.4f, 24.0f}, {15.5f + th.dx, 0.0f, 29.0f}, 6.0f);
                shoveText_  = th.what;
                shoveUntil_ = t + 1.9f;
            }
            // Under the caption, the rest of the time: how deep the water is at the feet, and the pace.
            if (t >= shoveUntil_) {
                const float d = std::max(sim_.WaterDepth(p->Position()), 0.0f);
                char        buf[120];
                std::snprintf(buf, sizeof buf, "agua: %.2f m nos pes | %.1f m/s%s", d, glm::length(glm::vec2(p->Velocity().x, p->Velocity().z)), d > 1.2f ? " | boiando" : "");
                shoveText_  = buf;
                shoveUntil_ = t + 0.02f;
            }
            break;
        }
        case 78: {  // a car driven off the quay: it floats, goes nose down and sinks; the driver gets out
            static int watched = -1;
            if (lt < 0.05f || watched >= static_cast<int>(sim_.Cars().size())) watched = -1;
            for (size_t i = 0; watched < 0 && i < sim_.Cars().size(); ++i)
                if (sim_.Cars()[i].get() == car) watched = static_cast<int>(i);
            if (p->Driving() && lt > 1.0f && lt < 3.2f) pedals(0.6f);
            if (at(16.0f)) c.vehicle = true;  // out of it while it floats
            for (const SimEvent& e : sim_.Events()) {
                if (e.type != SimEvent::Splash || e.b.y < 300.0f) continue;
                char buf[120];
                std::snprintf(buf, sizeof buf, "splash: entrou a %.1f m/s", e.value);
                shoveText_  = buf;
                shoveUntil_ = t + 1.6f;
            }
            if (watched >= 0 && sim_.GetWater()) {
                const Car&  w = *sim_.Cars()[static_cast<size_t>(watched)];
                const Xform o = w.vehicle.Origin();
                // The camera off its side, a little behind and above the water, on it all the way down.
                char cam[200];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", o.pos.x - 9.5f, 3.0f, o.pos.z + 4.5f, o.pos.x, std::max(o.pos.y, -3.0f), o.pos.z);
                dev_.camera = cam;
                if (t >= shoveUntil_) {
                    const WaterState* s     = sim_.GetWater()->State(w.vehicle.Body());
                    const float       pitch = Degrees(std::asin(std::clamp((o.rot * glm::vec3(0.0f, 0.0f, 1.0f)).y, -1.0f, 1.0f)));
                    char              buf[200];
                    std::snprintf(buf, sizeof buf, "%.0f s | agua dentro %.2f m3 | bico %.0f graus | %.0f%% embaixo%s", lt, s ? s->flooded : 0.0f, pitch, s ? 100.0f * s->submerged : 0.0f,
                                  sim_.CarDrowned(watched) ? " | motor afogado" : "");
                    shoveText_  = buf;
                    shoveUntil_ = t + 0.02f;
                }
            }
            break;
        }
        case 79: {  // under the water: the camera goes down into it
            auto look = [&](const glm::vec3& eye, const glm::vec3& target) {
                char cam[200];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
                dev_.camera = cam;
            };
            auto say = [&](const char* text, float hold) {
                shoveText_  = text;
                shoveUntil_ = t + hold;
            };
            if (lt < 11.0f) {
                // From under the one treading water, looking up: the surface from below, the sky only
                // straight up (Snell's window), the rest a dark mirror of the water.
                look({-3.5f + 0.12f * lt, -2.6f, 6.0f}, {0.0f, -0.3f, 10.0f});
                if (lt > 2.0f && lt < 5.0f) c.move = {0.0f, 1.0f};
                if (at(0.3f)) say("a superficie vista de baixo: o ceu so numa janela em cima (Snell, 48,6 graus); fora dela, espelho escuro", 5.0f);
            } else if (lt < 21.0f) {
                // Along the bottom toward the beach: what is far fades into the water's own colour.
                look({0.0f, -2.2f, 14.0f - 0.4f * (lt - 11.0f)}, {0.0f, -2.5f, -12.0f});
                if (at(11.2f)) say("olhando pro raso: o longe some na cor da agua, o vermelho vai antes", 4.0f);
            } else if (lt < 34.0f) {
                // Under the pier: things thrown in, seen from below.
                if (at(21.0f)) {
                    sim_.TeleportPlayerTo("agua_pier");
                    p = &sim_.Player();
                }
                look({11.0f, -2.6f, 26.5f}, {15.5f, -1.4f, 29.0f});
                auto block = [](const char* name, const glm::vec3& half, float mass, const glm::vec3& color) {
                    PropDef d;
                    d.name = name, d.shape.type = ShapeDesc::Box, d.shape.half = half, d.mass = mass, d.color = color;
                    return d;
                };
                struct Throw {
                    float       at, dx;
                    PropDef     def;
                    const char* what;
                };
                const Throw kThrows[] = {
                    {22.0f, -1.5f, PropLibrary::Crate(), "caixote boiando, visto de baixo"},
                    {24.5f, 0.5f, block("plank", {1.5f, 0.025f, 0.12f}, 9.0f, {0.66f, 0.52f, 0.34f}), "tabua deitada na superficie"},
                    {27.0f, -0.5f, block("steel_block", {0.12f, 0.12f, 0.12f}, 108.0f, {0.45f, 0.46f, 0.48f}), "bloco de aco descendo ate o fundo"},
                    {29.5f, 1.5f, PropLibrary::Barrel(), "barril vazio boiando"},
                };
                for (const Throw& th : kThrows) {
                    if (!at(th.at)) continue;
                    sim_.Launch(th.def, {15.5f + 0.3f * th.dx, 2.4f, 24.0f}, {15.5f + th.dx, 0.0f, 29.0f}, 6.0f);
                    say(th.what, 2.2f);
                }
            } else {
                // Down in the pit, 8.5 m under: the light has lost its red, the surface far above.
                if (at(34.0f)) {
                    sim_.TeleportPlayerTo("agua_poco");
                    p = &sim_.Player();
                }
                const float a = Radians(20.0f * (lt - 34.0f));
                look({-20.0f + 3.0f * std::cos(a), -8.5f, 32.0f + 3.0f * std::sin(a)}, {-20.0f, -0.5f, 32.0f});
                if (at(34.2f)) say("no poco, 8,5 m embaixo: so azul e verde, a superficie la em cima", 4.0f);
            }
            // The rest of the time: how deep the camera is.
            if (t >= shoveUntil_) {
                float top = 0.0f;
                float v[6];
                if (std::sscanf(dev_.camera.c_str(), "look:%f,%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6 && sim_.GetWater() &&
                    sim_.GetWater()->Surface(v[0], v[2], top)) {
                    char buf[120];
                    std::snprintf(buf, sizeof buf, "camera %.1f m embaixo d'agua", std::max(top - v[1], 0.0f));
                    shoveText_  = buf;
                    shoveUntil_ = t + 0.02f;
                }
            }
            break;
        }
        case 80: {  // foam and ripples: what goes on in the water leaves its mark on it
            auto look = [&](const glm::vec3& eye, const glm::vec3& target) {
                char cam[200];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
                dev_.camera = cam;
            };
            auto say = [&](const char* text, float hold) {
                shoveText_  = text;
                shoveUntil_ = t + hold;
            };
            if (lt < 13.0f) {
                // From the pier, things thrown in: the crater, the ring running out, the white water
                // thrown round, bursting away as a lace of bubbles.
                look({11.5f, 2.6f, 24.5f}, {15.5f, 0.0f, 29.5f});
                struct Throw {
                    float       at, dx;
                    PropDef     def;
                    const char* what;
                };
                PropDef steel;
                steel.name = "steel_block", steel.shape.type = ShapeDesc::Box, steel.shape.half = {0.12f, 0.12f, 0.12f}, steel.mass = 108.0f, steel.color = {0.45f, 0.46f, 0.48f};
                const Throw kThrows[] = {
                    {0.6f, 0.0f, PropLibrary::Crate(), "caixote: cratera, anel correndo pra fora, espuma que estoura aos poucos"},
                    {4.6f, -1.5f, steel, "aco 108 kg: entra rapido, mais espuma, anel maior"},
                    {8.6f, 1.5f, PropLibrary::Barrel(), "barril: boia balancando, aneis pequenos enquanto assenta"},
                };
                for (const Throw& th : kThrows) {
                    if (!at(th.at)) continue;
                    sim_.Launch(th.def, {15.5f + 0.3f * th.dx, 2.4f, 24.0f}, {15.5f + th.dx, 0.0f, 29.0f}, 6.0f);
                    say(th.what, 3.6f);
                }
            } else if (lt < 27.0f) {
                // Wading out from the beach: the wake behind the legs, ripples round them, a trail of
                // foam left on the water.
                if (at(13.0f)) {
                    sim_.TeleportPlayerTo("agua_raso");
                    p = &sim_.Player();
                    say("andando na agua: esteira atras das pernas, aneis em volta, rastro de espuma", 5.0f);
                }
                if (lt > 13.6f && lt < 21.0f) c.move = {0.0f, 1.0f};
                if (lt > 21.5f && lt < 25.5f) c.move = {std::sin(0.8f * (lt - 21.5f)), std::cos(0.8f * (lt - 21.5f))};
                const glm::vec3 me = p->Position();
                look(me + glm::vec3(-3.2f, 2.0f, -2.6f), me + glm::vec3(0.0f, -0.2f, 1.2f));
                if (at(21.5f)) say("virando: a esteira faz curva, a espuma de antes fica onde estava", 4.0f);
            } else if (lt < 35.0f) {
                // Rounds into the water: a small ring and a fleck of white each.
                const glm::vec3 aim{-6.0f, 0.0f, 16.0f};
                look(aim + glm::vec3(-3.5f, 2.2f, -3.5f), aim);
                for (int k = 0; k < 6; ++k) {
                    if (!at(28.0f + 1.0f * static_cast<float>(k))) continue;
                    BulletShot shot;
                    shot.weapon  = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
                    shot.shooter = -1;
                    const glm::vec3 hit = aim + glm::vec3(0.6f * std::sin(2.3f * static_cast<float>(k)), 0.0f, 0.6f * std::cos(1.7f * static_cast<float>(k)));
                    shot.from    = hit + glm::vec3(0.0f, 6.0f, -4.0f);
                    shot.dir     = glm::normalize(hit - shot.from);
                    sim_.Fire(shot);
                }
                if (at(27.2f)) say("tiros na agua: um anel pequeno e um pingo de espuma cada", 4.0f);
            } else {
                // The shore: foam where the water runs thin, coming and going with the swell.
                look({-6.0f, 1.4f, -31.0f}, {2.0f, 0.0f, -26.0f});
                if (at(35.0f)) say("a beira: espuma onde a agua fica rasa, indo e voltando com a onda", 5.0f);
            }
            // The rest of the time: the ripples and the foam on the water now, as measured.
            if (t >= shoveUntil_ && sim_.Ripples()) {
                const auto& st = sim_.Ripples()->GetStats();
                char        buf[160];
                std::snprintf(buf, sizeof buf, "ondulacao mais alta %.0f cm | espuma %.1f m2 | %.2f ms", 100.0f * st.most, st.foam, st.ms);
                shoveText_  = buf;
                shoveUntil_ = t + 0.02f;
            }
            break;
        }
        case 84: {  // how the water answers what goes into it, close up, with the numbers
            auto look = [&](const glm::vec3& eye, const glm::vec3& target) {
                char cam[200];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
                dev_.camera = cam;
            };
            auto say = [&](const char* text, float hold) {
                shoveText_  = text;
                shoveUntil_ = t + hold;
            };
            if (lt < 10.0f) {
                // Someone dropping in feet first from 1.5 m over 4.5 m of water.
                const glm::vec2 spot{-6.0f, 16.0f};
                if (at(0.5f) || at(5.5f)) sim_.TeleportPlayer({spot.x, 1.5f, spot.y}, 0.0f), p = &sim_.Player();
                look({spot.x - 3.5f, 1.4f, spot.y - 3.5f}, {spot.x, 0.6f, spot.y});
                if (at(0.6f)) say("pessoa cai de pe de 1,5 m: entra a 5,4 m/s; coroa de spray, jato no meio quando o buraco fecha", 4.0f);
            } else if (lt < 18.0f) {
                // A crate from 3 m.
                const glm::vec2 spot{2.0f, 14.0f};
                if (at(10.3f)) sim_.AddProp(PropLibrary::Crate(), {{spot.x, 3.3f, spot.y}, kQuatIdentity});
                look({spot.x - 4.0f, 1.6f, spot.y - 4.0f}, {spot.x, 0.5f, spot.y});
                if (at(10.3f)) say("caixote de 3 m (7,7 m/s): spray ate 2 m, trem de aneis, os longos na frente", 4.0f);
            } else if (lt < 32.0f) {
                // Jogging knee deep along the beach, then walking back.
                if (at(18.0f)) sim_.TeleportPlayer({-16.0f, sim_.GetLevel().fields.empty() ? 0.0f : sim_.GetLevel().fields[0].Height(-16.0f, -19.5f) + 0.05f, -19.5f}, 1.5707963f), p = &sim_.Player();
                if (lt > 18.8f && lt < 24.5f) c.move = {0.0f, 1.0f};
                if (lt > 25.5f && lt < 31.5f) c.move = {0.0f, -1.0f}, c.walk = true;
                const glm::vec3 me = p->Position();
                look(me + glm::vec3(0.0f, 1.3f, -3.6f), me + glm::vec3(0.0f, 0.3f, 0.0f));
                if (at(18.8f)) say("correndo com agua no joelho: a agua sobe na frente das pernas (v^2/2g) e voa", 5.0f);
                if (at(25.5f)) say("andando: onda de proa, esteira em V, pouco spray", 5.0f);
            } else if (lt < 38.0f) {
                // Rounds into the water.
                const glm::vec3 aim{-10.0f, 0.0f, 20.0f};
                look(aim + glm::vec3(-2.6f, 1.2f, -2.6f), aim + glm::vec3(0.0f, 0.4f, 0.0f));
                for (int k = 0; k < 3; ++k) {
                    if (!at(32.8f + 1.6f * static_cast<float>(k))) continue;
                    BulletShot shot;
                    shot.weapon  = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
                    shot.shooter = -1;
                    const glm::vec3 hit = aim + glm::vec3(0.5f * std::sin(2.3f * static_cast<float>(k)), 0.0f, 0.5f * std::cos(1.7f * static_cast<float>(k)));
                    shot.from = hit + glm::vec3(0.0f, 6.0f, -4.0f);
                    shot.dir  = glm::normalize(hit - shot.from);
                    sim_.Fire(shot);
                }
                if (at(32.2f)) say("tiros: pluma fina de meio metro a metro e meio, anel pequeno", 4.0f);
            } else {
                // A car flat from 2 m.
                const glm::vec2 spot{8.0f, 16.0f};
                if (at(38.3f) && !sim_.Cars().empty()) {
                    const int body = sim_.Cars()[0]->vehicle.Body();
                    sim_.Physics().SetPose(body, {{spot.x, 2.6f, spot.y}, kQuatIdentity});
                    sim_.Physics().SetVelocity(body, glm::vec3(0.0f), glm::vec3(0.0f));
                }
                look({spot.x - 9.0f, 2.4f, spot.y - 6.0f}, {spot.x, 0.3f, spot.y});
                if (at(38.3f)) say("carro de chapa a 2 m: folha de spray larga, sem jato (buraco largo), ondas de palmo", 5.0f);
            }
            // The rest of the time: the spray and the ripples now, as measured.
            if (t >= shoveUntil_ && sim_.Ripples()) {
                const auto& st = sim_.Ripples()->GetStats();
                char        buf[200];
                const WaterSpray* sp = sim_.Spray();
                std::snprintf(buf, sizeof buf, "spray %.1f m acima, %.1f kg no ar | ondulacao mais alta %.0f cm | espuma %.1f m2", sp ? sp->GetStats().highest : 0.0f,
                              sp ? sp->GetStats().aloft : 0.0f, 100.0f * st.most, st.foam);
                shoveText_  = buf;
                shoveUntil_ = t + 0.02f;
            }
            break;
        }
        case 82: {  // the forest: the trail walked, a turn round in the clearing, the valley from the crest
            // The trail's bends (world/ForestLevel.cpp, Ground::trail), walked one after another; the
            // fifth is the clearing's middle.
            static const glm::vec2 kWay[] = {{2.0f, -24.0f}, {-2.0f, -18.0f}, {-7.5f, -9.0f}, {-4.0f, 1.0f}, {2.0f, 6.0f}, {7.5f, 13.5f}, {6.5f, 21.0f}, {5.5f, 27.0f}};
            constexpr int          kWays = static_cast<int>(sizeof(kWay) / sizeof(kWay[0])), kClearing = 4;
            constexpr float        kRound = 10.0f;  // s for the turn round in the clearing
            static float           roundFrom = -1.0f;
            if (tourPick_ < 0) tourPick_ = 0, roundFrom = -1.0f;
            ThirdPersonCamera& cam  = sim_.Camera();
            const glm::vec3    feet = p->Position();
            const glm::vec2    at2{feet.x, feet.z};
            const char*        what = "a trilha";
            if (tourPick_ < kWays && glm::length(kWay[tourPick_] - at2) < 1.2f) {
                if (tourPick_ == kClearing && roundFrom < 0.0f) roundFrom = lt;
                if (tourPick_ != kClearing || lt > roundFrom + kRound) {
                    std::printf("## forest walk: bend %d reached at %.1f s%c", tourPick_, lt, 10);
                    ++tourPick_;
                }
            }
            const bool turning = roundFrom >= 0.0f && lt < roundFrom + kRound;
            if (std::floor(lt / 4.0f) != std::floor(tourPrev_ / 4.0f))
                std::printf("## forest walk: %.0f s at (%.1f, %.2f, %.1f), speed %.2f m/s, heading for bend %d%c", lt, feet.x, feet.y, feet.z, glm::length(Flatten(p->Velocity())), tourPick_, 10);
            if (lt < 2.5f) {
                what = "o muro sul: a mata fecha na altura do olho";
            } else if (turning) {
                // Round once on the spot: the trees all about, near and far (the far ones are cards,
                // swapped in where nobody sees it).
                what = "clareira: uma volta inteira (as arvores longe viram cartoes sem aparecer)";
                cam.SetAngles(cam.Yaw() + 2.0f * kPi / (kRound * 60.0f), -0.05f);
            } else if (tourPick_ < kWays) {
                const glm::vec2 to2  = kWay[tourPick_] - at2;
                const glm::vec3 to   = glm::normalize(glm::vec3(to2.x, 0.0f, to2.y));
                const float     turn = AngleDiff(YawOf(to), cam.Yaw());
                cam.SetAngles(cam.Yaw() + glm::clamp(turn, -1.6f / 60.0f, 1.6f / 60.0f), -0.12f);
                c.move = {glm::dot(to, cam.FlatRight()), glm::dot(to, cam.FlatForward())};
                c.walk = true;
                if (glm::length(at2 - glm::vec2(-6.6f, -11.6f)) < 3.0f) what = "a poca na curva da trilha: lama em volta, a agua espelha so o ceu que se ve dali";
                else if (tourPick_ >= kClearing + 2) what = "a subida para a crista: pedras, raizes";
            } else {
                what = "a crista: o vale na nevoa, raios de sol";
                cam.SetAngles(cam.Yaw() + glm::clamp(AngleDiff(0.0f, cam.Yaw()), -1.0f / 60.0f, 1.0f / 60.0f), -0.10f);
            }
            // What it costs, frame by frame: plants drawn and how, the GPU's passes.
            char line[260] = "";
            if (const NatureRender* nr = render_.Nature()) {
                const auto  n  = nr->LastFrame();
                const auto& rs = se::Application::Get().GetRenderer().GetSceneRenderer().GetStats();
                std::snprintf(line, sizeof line, " | plantas %d de %d, %.1f M tri, %zu lotes, %zu cartoes | GPU sombra %.1f + cena %.1f ms", n.drawn, n.plants,
                              static_cast<double>(n.triangles) / 1e6, n.batches, n.impostors, rs.ShadowGpuMs, rs.SceneGpuMs);
            }
            shoveText_  = std::string(what) + line;
            shoveUntil_ = t + 0.02f;
            break;
        }
        case 83: {  // the forest's ground cover: through the clearing's grass, a turn round, across the trail
            // Off the trail through the grass, a turn round on the spot, across the trail.
            static const glm::vec2 kWay[] = {{-1.0f, 10.0f}, {1.0f, 11.0f}, {7.0f, 4.0f}, {10.0f, 9.0f}};
            constexpr int          kWays = static_cast<int>(sizeof(kWay) / sizeof(kWay[0])), kRoundAt = 2;
            constexpr float        kRound = 14.0f;  // s for the turn round
            static float           roundFrom = -1.0f;
            if (tourPick_ < 0) tourPick_ = 0, roundFrom = -1.0f;
            ThirdPersonCamera& cam  = sim_.Camera();
            const glm::vec3    feet = p->Position();
            const glm::vec2    at2{feet.x, feet.z};
            if (tourPick_ < kWays && glm::length(kWay[tourPick_] - at2) < 1.0f) {
                std::printf("## forest grass: point %d reached at %.1f s%c", tourPick_, lt, 10);
                ++tourPick_;
                if (tourPick_ == kRoundAt) roundFrom = lt;
            }
            const bool  turning = roundFrom >= 0.0f && lt < roundFrom + kRound;
            const char* what    = "pela grama, fora da trilha";
            if (turning) {
                // Round once, looking low over the grass: whole tufts near, thinner and fewer (each
                // grown) further off, none past 25 m in the mist.
                what = "uma volta: touceiras cheias perto, mais finas e mais raras longe (sem pular)";
                cam.SetAngles(cam.Yaw() + 2.0f * kPi / (kRound * 60.0f), 0.02f);
            } else if (tourPick_ < kWays) {
                const glm::vec2 to2  = kWay[tourPick_] - at2;
                const glm::vec3 to   = glm::normalize(glm::vec3(to2.x, 0.0f, to2.y));
                const float     turn = AngleDiff(YawOf(to), cam.Yaw());
                cam.SetAngles(cam.Yaw() + glm::clamp(turn, -1.6f / 60.0f, 1.6f / 60.0f), -0.10f);
                c.move = {glm::dot(to, cam.FlatRight()), glm::dot(to, cam.FlatForward())};
                c.walk = true;
                if (tourPick_ == kRoundAt) what = "atravessando a trilha: pisada, sem grama no meio";
            } else {
                what = "a grama da clareira";
            }
            if (std::floor(lt / 4.0f) != std::floor(tourPrev_ / 4.0f))
                std::printf("## forest grass: %.0f s at (%.1f, %.2f, %.1f), heading for point %d%c", lt, feet.x, feet.y, feet.z, tourPick_, 10);
            // What it costs, frame by frame: the cover drawn and how, the GPU's scene pass.
            char line[220] = "";
            if (const NatureRender* nr = render_.Nature()) {
                const auto  n  = nr->LastFrame();
                const auto& rs = se::Application::Get().GetRenderer().GetSceneRenderer().GetStats();
                std::snprintf(line, sizeof line, " | grama %zu de %zu (%zu cartoes), %.2f M tri, %zu lotes | GPU cena %.1f ms", n.coverDrawn, n.cover, n.coverImpostors,
                              static_cast<double>(n.coverTriangles) / 1e6, n.coverBatches, rs.SceneGpuMs);
            }
            shoveText_  = std::string(what) + line;
            shoveUntil_ = t + 0.02f;
            break;
        }
        case 81: {  // real waves: the wind's sea, a floater riding it, the waves cut down in the shallows
            auto look = [&](const glm::vec3& eye, const glm::vec3& target) {
                char cam[200];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
                dev_.camera = cam;
            };
            const char* what   = "";
            glm::vec3   target = {0.0f, 0.0f, 90.0f};
            if (lt < 12.0f) {
                what = "mar aberto, vento 7 m/s: cristas pontudas e cavados largos; carneirinhos onde a crista dobra, a espuma fica e se desfaz";
                look({0.0f, 6.0f, 47.0f}, target);
            } else if (lt < 22.0f) {
                what   = "caixote boiando: sobe na crista, desce no cavado (a mesma conta na fisica e no desenho)";
                target = {-6.0f, 0.2f, 34.0f};
                look({-9.5f, 1.6f, 28.0f}, target);
            } else if (lt < 32.0f) {
                what   = "no raso a onda freia (3,2 m/s a 1 m de fundo, 8 m/s no fundo), encurta, vira para a praia, cresce e arrebenta: a crista tomba para a frente e a espuma fica atras";
                target = {3.0f, 0.0f, -14.0f};
                look({7.0f, 2.4f, -29.0f}, target);
            } else if (lt < 42.0f) {
                what   = "na areia: a onda quebrada sobe a rampa e volta (espraiamento), ate uns 0,5 m acima do nivel, como medido em praias";
                target = {0.0f, 0.1f, -24.0f};
                look({5.0f, 1.3f, -33.0f}, target);
            } else {
                what   = "do alto: os carneirinhos espalhados, cada um com o rastro de espuma atras";
                target = {0.0f, 0.0f, 75.0f};
                look({0.0f, 24.0f, 30.0f}, target);
            }
            // What the water there is doing, as the physics has it.
            float h = 0.0f;
            if (sim_.GetWater()) sim_.GetWater()->Surface(target.x, target.z, h);
            char buf[220];
            std::snprintf(buf, sizeof buf, "%s | superficie no alvo %+.2f m", what, h);
            shoveText_  = buf;
            shoveUntil_ = t + 0.02f;
            break;
        }
        case 87:    // what a round goes through, lane by lane
        case 88:    // what breaks where it is struck
        case 89:    // the trail along the whole of a round's way
        case 90: {  // holes that stay drawn: 600 laid at once, the camera turned round and walked along them
            // Where the player stands (and what is seen from where) from a time on; then rounds,
            // each at a point (the camera turned to it first), one at a time or held for a burst.
            struct Station {
                float       from;
                glm::vec3   stand;
                float       yawDeg;
                const char* camera;
                const char* text;
            };
            struct Round {
                float       at;
                glm::vec3   target;
                WeaponModel weapon;
                float       hold;  // s the trigger is held (0: one round)
                const char* text;
            };
            static const Station k87[] = {
                {0.0f, {0.0f, 0.0f, 0.0f}, 0.0f, "look:-4.5,2.6,2,0,1.2,8", "duas tabuas de pinho de 25 mm e a parede"},
                {6.0f, {4.0f, 0.0f, 0.0f}, 0.0f, "look:0.3,2.4,2.5,4,1.3,8", "vidro, e a parede 4 m atras"},
                {12.0f, {8.0f, 0.0f, 0.0f}, 0.0f, "look:3.8,2.8,3.5,8,1.2,8", "tabua quase de lado (8 graus): o tiro resvala"},
                {16.0f, {9.46f, 0.0f, 0.15f}, -12.0f, "look:3.8,2.8,3.5,8,1.2,8", "a mesma tabua a 20 graus: atravessa"},
                {20.0f, {12.0f, 0.0f, 0.0f}, 0.0f, "look:7.5,2.8,2.5,12,1.2,9", "oito tabuas: pistola para na sexta; fuzil passa todas"},
                {28.0f, {17.0f, 0.0f, 0.0f}, 0.0f, "look:12.5,2.5,3,17,1,9", "carro de lado: pistola fica na porta de la; fuzil atravessa"},
            };
            static const Round r87[] = {
                {2.5f, {0.0f, 1.2f, 6.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {4.0f, {0.25f, 1.0f, 6.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {8.5f, {4.0f, 1.3f, 6.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {10.0f, {4.25f, 1.55f, 6.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {14.0f, {8.0f, 1.2f, 7.0f}, WeaponModel::Rifle, 0.0f, "fuzil"},
                {18.0f, {8.0f, 1.2f, 7.0f}, WeaponModel::Rifle, 0.0f, "fuzil"},
                {22.5f, {12.0f, 1.2f, 4.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {25.5f, {12.0f, 1.0f, 4.0f}, WeaponModel::Rifle, 0.0f, "fuzil"},
                {30.5f, {16.8f, 0.85f, 6.2f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {33.5f, {17.2f, 0.85f, 6.2f}, WeaponModel::Rifle, 0.0f, "fuzil"},
            };
            static const Station k88[] = {
                {0.0f, {25.5f, 0.0f, 0.0f}, 0.0f, "look:19.5,2.2,2.5,25.5,1.1,7", "vidro: quebra a partir do furo"},
                {9.0f, {25.5f, 0.0f, 0.0f}, 0.0f, "look:21.5,2.0,3,25.9,1.1,6.5", "tabua presa nas pontas: aguenta quatro tiros, quebra no quinto"},
                {18.0f, {27.0f, 0.0f, 0.0f}, 0.0f, "look:23.5,2.2,2.5,28.6,1.2,7", "compensado: escopeta"},
                {25.0f, {25.5f, 0.0f, 0.0f}, 0.0f, "look:24,1.1,3,25,0.1,7", "os pedacos caem e assentam"},
            };
            static const Round r88[] = {
                {2.0f, {22.0f, 1.3f, 6.0f}, WeaponModel::Pistol, 0.0f, "vidro: primeiro tiro"},
                {4.0f, {22.3f, 1.6f, 6.0f}, WeaponModel::Pistol, 0.0f, "vidro: segundo tiro, onde ainda esta inteiro"},
                {6.0f, {21.75f, 0.95f, 6.0f}, WeaponModel::Pistol, 0.0f, "vidro: terceiro tiro, embaixo"},
                {7.5f, {23.6f, 1.15f, 6.0f}, WeaponModel::Pistol, 0.0f, "o outro vidro"},
                {11.0f, {25.2f, 1.1f, 6.0f}, WeaponModel::Pistol, 0.0f, "tabua: 1"},
                {12.2f, {25.3f, 1.1f, 6.0f}, WeaponModel::Pistol, 0.0f, "tabua: 2"},
                {13.4f, {26.5f, 1.1f, 6.0f}, WeaponModel::Pistol, 0.0f, "tabua: 3"},
                {14.6f, {26.6f, 1.1f, 6.0f}, WeaponModel::Pistol, 0.0f, "tabua: 4"},
                {16.0f, {25.9f, 1.1f, 6.0f}, WeaponModel::Pistol, 0.0f, "tabua: 5, quebra"},
                {20.5f, {28.6f, 1.3f, 6.0f}, WeaponModel::Shotgun, 0.0f, "escopeta"},
                {22.5f, {28.3f, 1.0f, 6.0f}, WeaponModel::Shotgun, 0.0f, "escopeta"},
            };
            static const Station k89[] = {
                {0.0f, {60.0f, 0.0f, 0.0f}, 0.0f, "look:56.5,2.1,3.5,60,1.5,30", "85 m ate a parede: o rastro vai da boca do cano ao impacto"},
                {13.0f, {12.0f, 0.0f, 0.0f}, 0.0f, "look:7.5,2.8,2.5,12,1.2,9", "atraves das tabuas: o rastro segue o desvio"},
            };
            static const Round r89[] = {
                {2.0f, {60.0f, 1.6f, 85.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {3.5f, {59.0f, 1.2f, 85.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {5.0f, {61.0f, 2.0f, 85.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
                {7.5f, {60.0f, 1.6f, 85.0f}, WeaponModel::Rifle, 1.4f, "fuzil em rajada (um tracante a cada quatro)"},
                {15.5f, {12.0f, 1.1f, 4.0f}, WeaponModel::Rifle, 0.0f, "fuzil"},
                {17.5f, {12.1f, 1.3f, 4.0f}, WeaponModel::Rifle, 0.0f, "fuzil"},
                {19.5f, {11.9f, 1.0f, 4.0f}, WeaponModel::Pistol, 0.0f, "pistola"},
            };
            static const Station k90[] = {
                {0.0f, {43.0f, 0.0f, 3.0f}, 0.0f, "", "600 furos postos de uma vez na parede"},
            };
            static const Round r90[] = {
                {23.0f, {40.0f, 2.0f, 15.0f}, WeaponModel::Rifle, 1.2f, "fuzil: mais furos"},
                {26.0f, {46.0f, 1.2f, 15.0f}, WeaponModel::Rifle, 1.2f, "fuzil: mais furos"},
            };
            const Station* stations = index == 87 ? k87 : index == 88 ? k88 : index == 89 ? k89 : k90;
            const Round*   rounds   = index == 87 ? r87 : index == 88 ? r88 : index == 89 ? r89 : r90;
            const int      nStations = index == 87 ? 6 : index == 88 ? 4 : index == 89 ? 2 : 1;
            const int      nRounds   = index == 87 ? 10 : index == 88 ? 11 : index == 89 ? 7 : 2;
            for (int k = 0; k < nStations; ++k) {
                const Station& st = stations[k];
                if (!at(st.from + 0.05f)) continue;
                sim_.TeleportPlayer(st.stand, Radians(st.yawDeg));
                p = &sim_.Player();
                sim_.Camera().SetAngles(Radians(st.yawDeg), -0.05f);
                if (!(std::string(st.camera).empty() && Env("LOCO_TOUR_CAMERA").empty())) dev_.camera = Env("LOCO_TOUR_CAMERA").empty() ? st.camera : Env("LOCO_TOUR_CAMERA");
                shoveText_  = st.text;
                shoveUntil_ = t + 3.5f;
            }
            // One round at a time, in order: the weapon taken out 2.5 s before it, the camera turned
            // to it 1.6 s before, and held there until the round has gone (taking a weapon out can
            // hold the trigger back past its time; the aim let go before that sent it off wide, from
            // the hip, or at the next round's mark).
            static int seg = -1, next = 0, armed = -1, shotsBefore = 0;
            if (seg != index || lt < 0.05f) seg = index, next = 0, armed = -1;
            for (int k = next; k < nRounds; ++k) {
                const Round& rd = rounds[k];
                if ((at(rd.at - 2.5f) || at(rd.at - 1.0f)) && p->EquippedModel() != rd.weapon) c.pickWeapon = static_cast<int>(rd.weapon);
            }
            const Round* now = next < nRounds && lt >= rounds[next].at - 1.6f ? &rounds[next] : nullptr;
            gTourAiming      = now != nullptr;
            if (now) {
                if (armed != next) armed = next, shotsBefore = gTourShots;  // (the rounds gone before this one)
                gTourAim = now->target;
                c.aim    = true;
                const glm::vec3 d = now->target - sim_.Camera().Position();
                // Held on the mark through a burst as a shooter does: pulled down by as much as the
                // kick has lifted the view (it is added on top of the angle set here: what the view
                // points at, less the angle set the frame before). Unheld, a burst climbed 0.45 m at
                // 85 m.
                static float set = 0.0f;
                const float  want = std::atan2(d.y, glm::length(glm::vec2(d.x, d.z)));
                const float  kick = std::clamp(std::asin(std::clamp(sim_.Camera().Forward().y, -1.0f, 1.0f)) - set, 0.0f, 0.2f);
                set               = now->hold > 0.0f && lt > now->at ? want - kick : want;
                sim_.Camera().SetAngles(std::atan2(d.x, d.z), set);
                if (at(now->at)) shoveText_ = now->text, shoveUntil_ = t + 1.6f;
                if (now->hold > 0.0f) {
                    c.fire = lt >= now->at && lt <= now->at + now->hold;
                    if (lt > now->at + now->hold + 0.3f) ++next;
                } else if (lt >= now->at) {
                    // Pressed, let go, pressed again every quarter second until it has gone (a press
                    // while the weapon is not yet up is kept, and goes when it is).
                    if (gTourShots > shotsBefore) ++next;
                    else c.fire = static_cast<int>((lt - now->at) / 0.25f) % 2 == 0;
                }
            }
            if (index == 90) {
                // 600 holes laid at once over the wall, scattered; then the camera goes round on the
                // spot, then the player walks along the wall: every hole on the screen stays.
                if (at(1.0f)) {
                    for (int k = 0; k < 600; ++k) {
                        const float u = std::fmod(static_cast<float>(k) * 0.6180339f, 1.0f), v = std::fmod(static_cast<float>(k) * 0.4142136f + 0.13f, 1.0f);
                        render_.AddBulletHole({33.6f + 18.8f * u, 0.15f + 3.7f * v, 15.0f}, {0.0f, 0.0f, -1.0f});
                    }
                }
                if (lt >= 4.0f && lt < 14.0f) {
                    sim_.Camera().SetAngles(Radians(36.0f * (lt - 4.0f)), -0.05f);
                    if (at(4.0f)) shoveText_ = "a camera gira no lugar", shoveUntil_ = t + 3.0f;
                }
                if (lt >= 14.0f && lt < 21.0f) {
                    sim_.Camera().SetAngles(0.0f, -0.08f);
                    c.move = {lt < 17.5f ? 1.0f : -1.0f, 0.0f};
                    c.walk = true;
                    if (at(14.0f)) shoveText_ = "andando ao longo da parede", shoveUntil_ = t + 3.0f;
                }
            }
            break;
        }
        case 85: {  // the test gun on the range: each load at the ground ahead, a little apart; the barrel at the one down the range
            if (at(0.4f)) c.pickWeapon = static_cast<int>(WeaponModel::PropGun);
            if (at(1.5f)) {
                sim_.TeleportPlayer({-12.8f - sim_.Camera().tuning.aimShoulder, 0.0f, -7.0f}, kPi);
                sim_.Camera().SetAngles(kPi, -0.12f);
            }
            c.aim         = lt >= 2.0f;
            const int n   = static_cast<int>(PropLibrary::GunLoads().size());
            for (int k = 0; k < n; ++k) {
                const float from = 2.5f + 4.0f * static_cast<float>(k);
                // Fired straight along the aim: level first (it drops short), then tilted up (it
                // goes further). The last, the barrel, at the one down the range, tilted up to reach.
                const float yaw = k == n - 1 ? kPi : kPi + 0.14f * static_cast<float>(k - 2);
                if (at(from)) {
                    c.gunLoad = k;
                    sim_.Camera().SetAngles(yaw, k == n - 1 ? 0.3f : 0.0f);
                    shoveText_  = std::string("roda do mouse: ") + PropLibrary::GunLoads()[static_cast<size_t>(k)].label + (k == n - 1 ? "" : ", mira reta");
                    shoveUntil_ = t + 1.6f;
                }
                if (k < n - 1 && at(from + 2.0f)) {
                    sim_.Camera().SetAngles(yaw, 0.3f);
                    shoveText_  = "arma inclinada para cima";
                    shoveUntil_ = t + 1.2f;
                }
                if (at(from + 1.4f) || (k < n - 1 && at(from + 2.6f))) c.fire = true;
            }
            break;
        }
        case 75: {  // dropped standing still from 2, 3, 3.5 and 5 m onto the pad
            struct Beat {
                float at, height;
            };
            static const Beat kBeats[] = {{1.0f, 2.0f}, {9.0f, 3.0f}, {17.0f, 3.5f}, {25.0f, 5.0f}};
            for (const Beat& b : kBeats) {
                if (!at(b.at)) continue;
                sim_.TeleportPlayerTo("shove");
                p = &sim_.Player();
                sim_.TeleportPlayer(p->Position() + kUp * b.height, p->Yaw());
                char buf[160];
                std::snprintf(buf, sizeof buf, "queda de %.1f m, parado", b.height);
                shoveText_  = buf;
                shoveUntil_ = t + 1.5f;
            }
            // The landing as it goes: how far down the hips are, and the legs' state.
            const auto& st = p->Body().State();
            if (p->State() == BodyState::Ragdoll && st.landing > 0.0f && shoveUntil_ < t + 0.2f) {
                char buf[160];
                std::snprintf(buf, sizeof buf, "aterrissando | quadril a %.0f cm | %s | impacto %.1f m/s", st.hipsHeight * 100.0f, st.landGave ? "pernas cederam" : "pernas seguram",
                              st.impactSpeed);
                shoveText_  = buf;
                shoveUntil_ = t + 0.3f;
            }
            break;
        }
        case 18: {  // shoves on the chest from every side, growing
            struct Shove {
                float at, deg, impulse;  // deg: 0 = from behind, 90 = from the right
            };
            static const Shove kShoves[] = {{1.0f, 0.0f, 20.0f}, {3.5f, 90.0f, 30.0f}, {6.0f, 180.0f, 30.0f}, {8.5f, 270.0f, 30.0f}, {11.0f, 0.0f, 45.0f}};
            // (The ram leaves 1.8 m away: launched a little before the time the shove is due.)
            for (const Shove& s : kShoves) {
                if (at(s.at)) throwAt(ram(), Ragdoll::Torso, s.deg, s.impulse / 6.0f, "aríete");
            }
            break;
        }
        case 19: {  // hard shoves: from the front, then from the right
            if (at(1.0f) || at(7.5f)) throwAt(ram(), Ragdoll::Torso, lt < 5.0f ? 180.0f : 90.0f, 75.0f / 6.0f, "aríete");
            break;
        }
        case 25: {  // things of every weight and speed, on several parts of the body
            if (at(1.0f)) throwAt(thing("tennis", 0.058f, {0.80f, 0.90f, 0.20f}, 0.033f), Ragdoll::Torso, 180.0f, 25.0f, "bola de tênis no peito");
            if (at(4.0f)) throwAt(thing("football", 0.43f, {0.95f, 0.95f, 0.95f}, 0.11f), Ragdoll::Torso, 180.0f, 20.0f, "bola de futebol no peito");
            if (at(7.0f)) throwAt(thing("football", 0.43f, {0.95f, 0.95f, 0.95f}, 0.11f), Ragdoll::Head, 90.0f, 18.0f, "bola de futebol na cabeça");
            if (at(10.0f)) throwAt(thing("medball", 3.0f, {0.90f, 0.50f, 0.10f}, 0.12f), Ragdoll::Torso, 180.0f, 8.0f, "bola medicinal no peito");
            if (at(13.5f)) throwAt(thing("medball", 6.0f, {0.75f, 0.30f, 0.10f}, 0.15f), Ragdoll::Torso, 0.0f, 8.0f, "bola medicinal nas costas");
            if (at(17.5f)) throwAt(thing("sandbag", 12.0f, {0.55f, 0.48f, 0.35f}, 0.0f, {0.16f, 0.11f, 0.24f}), Ragdoll::ThighL, 270.0f, 6.0f, "saco de areia na coxa");
            if (at(22.0f)) throwAt(PropLibrary::Barrel(), Ragdoll::Torso, 180.0f, 5.0f, "barril no peito");
            break;
        }
        case 26: {  // bullets
            if (at(1.0f)) shootAt(PropLibrary::Pistol().weapon, Ragdoll::ForeArmL, 180.0f, "tiro de pistola no antebraço esquerdo");
            if (at(4.5f)) shootAt(PropLibrary::Pistol().weapon, Ragdoll::ThighR, 180.0f, "tiro de pistola na coxa direita");
            if (at(9.0f)) shootAt(PropLibrary::Rifle().weapon, Ragdoll::Torso, 135.0f, "tiro de rifle no peito");
            if (at(13.0f)) shootAt(PropLibrary::Pistol().weapon, Ragdoll::Head, 180.0f, "tiro de pistola na cabeça");
            break;
        }
        case 20:  // walk off the edge of a tower
        case 21:
        case 22:
        case 23:
            if (lt >= 0.6f && lt < 2.4f && p->State() != BodyState::Ragdoll) c.move = {0.0f, 1.0f};
            break;
        case 24:  // sprinting, then shot dead
            if (lt >= 0.4f && lt < 3.0f) {
                c.move   = {0.0f, 1.0f};
                c.sprint = true;
            }
            if (at(3.0f)) {
                HitInfo h;
                h.part    = Ragdoll::Torso;
                h.point   = p->ChestWorld();
                h.dir     = -p->Forward();
                h.impulse = 8.0f;
                h.damage  = 500.0f;
                p->OnHit(h);
            }
            break;
        case 27: {  // the climb and vault course, one lane after another
            struct Shot {
                float       at, length;
                const char* lane;
                int         gait;   // 0 from the standing mark, 1 walking up, 2 jogging up
                float       press;  // m from the face where jump is pressed
            };
            static const Shot kShots[] = {{0.0f, 4.5f, "mantle1", 2, 2.4f},  {4.5f, 4.5f, "mantle1_5", 0, 0.0f}, {9.0f, 5.5f, "climb2_5", 0, 0.0f},
                                          {14.5f, 5.0f, "hurdle1", 2, 2.4f}, {19.5f, 4.5f, "angled", 2, 2.4f},   {24.0f, 8.0f, "steps", 1, 1.6f},
                                          {32.0f, 9.0f, "climb2", 0, 0.0f}};
            const Shot* s = &kShots[0];
            for (const Shot& k : kShots) {
                if (lt >= k.at) s = &k;
            }
            const std::string marker = std::string("trav_") + s->lane;
            if (at(s->at)) {
                sim_.TeleportPlayerTo(s->gait == 0 ? marker + "_near" : marker);
                tourStarts_  = p->Traversal().started;
                tourPressed_ = false;
            }
            const float st    = lt - s->at;
            const float zFace = 34.0f;  // every lane's face (Level.cpp, section 12)
            const int   done  = p->Traversal().started - tourStarts_;
            const bool  busy  = p->Traversal().active;
            const bool  twice = std::string(s->lane) == "steps";
            const float toFace = (twice && done >= 1 ? zFace + 1.6f : zFace) - p->Position().z;
            if (st > 0.5f && s->gait != 0 && done < (twice ? 2 : 1)) {
                c.move = {0.0f, 1.0f};
                c.walk = s->gait == 1;
            }
            // Jump once for each thing to get over.
            const bool first  = !tourPressed_ && (s->gait == 0 ? st > 0.8f : st > 0.5f && toFace <= s->press);
            const bool second = twice && done == 1 && !busy && toFace <= 0.9f;
            if (first || second) c.jump = tourPressed_ = true;
            // The last one is shot from above, halfway up: the body takes over, falls and gets up.
            if (std::string(s->lane) == "climb2" && at(s->at + 1.5f)) {
                HitInfo h;
                h.part    = Ragdoll::Torso;
                h.point   = p->ChestWorld();
                h.dir     = -p->Forward();
                h.impulse = 8.0f;
                h.damage  = 20.0f;
                p->OnHit(h);
                shoveTo_    = h.point - h.dir * 0.25f;
                shoveFrom_  = shoveTo_ - h.dir * 0.8f;
                arrowUntil_ = t + 0.9f;
                shoveText_  = "tiro no peito no meio da escalada";
                shoveUntil_ = t + 3.0f;
            }
            // What each lane ended in, in text: the tour is checked without watching it.
            if (at(s->at + s->length - 0.1f)) {
                std::printf("## course %s: %d move(s), %s, feet %.2f m, %s\n", s->lane, done, p->Traversal().slot.c_str(), p->Position().y, ToString(p->State()));
                std::fflush(stdout);
            }
            // A fixed camera for each lane: before the face and to one side, clear of the neighbours.
            if (const auto* m = sim_.GetLevel().FindMarker(marker)) {
                char cam[160];
                std::snprintf(cam, sizeof cam, "look:%.2f,2.9,%.2f,%.2f,1.1,%.2f", m->pos.x - 5.0f, zFace - 8.0f, m->pos.x, twice ? zFace - 0.8f : zFace - 1.8f);
                dev_.camera = cam;
            }
            break;
        }
        case 31: {  // aiming over the walls of the cover station (Level.cpp, section 14), seen from the side
            struct Shot {
                float       at;
                const char* wall;
                bool        crouch, rifle;
            };
            static const Shot kShots[] = {{0.0f, "cover1", false, false}, {6.5f, "cover1_4", false, false}, {13.0f, "cover1_2", true, false},
                                          {19.5f, "cover1_4", false, true}, {26.0f, "cover1_8", false, true}};
            const Shot* s = &kShots[0];
            for (const Shot& k : kShots) {
                if (lt >= k.at) s = &k;
            }
            const float st = lt - s->at;
            if (at(s->at)) {
                sim_.TeleportPlayerTo(s->wall);
                const WeaponKind want = s->rifle ? WeaponKind::Rifle : WeaponKind::Pistol;
                if (p->Equipped() != want) sim_.GiveWeapon(*p, s->rifle ? WeaponModel::Rifle : WeaponModel::Pistol, true);
            }
            crouchToggle_ = s->crouch && st > 0.2f;
            c.aim         = st > 1.6f && st < 5.8f;
            c.fire        = st > 3.2f && st < 5.2f && taps(0.4f);
            if (at(s->at + 5.0f)) {
                const auto& m = p->Metrics();
                std::printf("## cover %s %s%s: lift %.2f m, block %.2f, stood up %d, muzzle in wall %.3f m, muzzle at %.2f m\n", s->wall, s->rifle ? "rifle" : "pistol",
                            s->crouch ? " crouched" : "", m.coverLift, m.wallBlock, m.coverRise ? 1 : 0, m.muzzleInWall, p->Debug().muzzleWorld.y);
                std::fflush(stdout);
            }
            if (const auto* m = sim_.GetLevel().FindMarker(s->wall)) {
                char cam[160];
                std::snprintf(cam, sizeof cam, "look:%.2f,1.9,%.2f,%.2f,1.25,%.2f", m->pos.x + 2.6f, m->pos.z + 1.5f, m->pos.x, m->pos.z - 0.45f);
                dev_.camera = cam;
            }
            break;
        }
        case 32: {  // the climb edges station (Level.cpp, section 15): each shape, then one it refuses
            struct Shot {
                float       at;
                glm::vec3   stand;  // facing +Z
                float       faces[3];  // z of each face to get over, in turn
                int         count, gait;  // gait 0: from standing, 1 walking up, 2 jogging up
                float       press;        // m from the face jump is pressed (walking or jogging up)
                const char* what;
            };
            static const Shot kShots[] = {{0.0f, {33.0f, 0.0f, 10.4f}, {11.8f, 12.6f, 13.4f}, 3, 1, 1.0f, "pyramid"},
                                          {10.0f, {40.0f, 0.0f, 8.6f}, {12.0f}, 1, 2, 2.4f, "wall 1.4 m"},
                                          {15.5f, {40.0f, 0.0f, 13.6f}, {16.35f}, 1, 1, 1.6f, "beam 1 m"},
                                          {21.0f, {40.0f, 0.0f, 18.8f}, {19.5f}, 1, 0, 0.0f, "container 2.6 m"},
                                          {27.0f, {33.0f, 0.0f, 23.0f}, {23.7f}, 1, 0, 0.0f, "block 3.4 m"}};
            const Shot* s = &kShots[0];
            for (const Shot& k : kShots) {
                if (lt >= k.at) s = &k;
            }
            const float st = lt - s->at;
            static int  presses = 0;
            if (at(s->at)) {
                sim_.TeleportPlayer(s->stand, 0.0f);
                tourStarts_ = p->Traversal().started;
                presses     = 0;
            }
            const int   done   = p->Traversal().started - tourStarts_;
            const bool  busy   = p->Traversal().active;
            const float toFace = s->faces[std::min(done, s->count - 1)] - p->Position().z;
            if (st > 0.5f && s->gait != 0 && done < s->count) {
                c.move = {0.0f, 1.0f};
                c.walk = s->gait == 1;
            }
            // One jump for each face, pressed once the last move is over and the next face is near
            // (one that starts nothing is not pressed again: the refusal is what is shown).
            if (done < s->count && presses == done && !busy && (s->gait == 0 ? st > 0.8f : st > 0.5f && toFace <= (done == 0 ? s->press : 0.9f))) {
                c.jump = true;
                ++presses;
            }
            const size_t i    = static_cast<size_t>(s - kShots);
            const float  ends = i + 1 < sizeof(kShots) / sizeof(kShots[0]) ? kShots[i + 1].at : 31.0f;
            if (at(ends - 0.15f)) {
                std::printf("## edges %s: %d move(s), %s, feet %.2f m at z %.2f, %s\n", s->what, done, p->Traversal().slot.c_str(), p->Position().y, p->Position().z,
                            ToString(p->State()));
                std::fflush(stdout);
            }
            char cam[160];
            std::snprintf(cam, sizeof cam, "look:%.2f,3.2,%.2f,%.2f,1.2,%.2f", s->stand.x - 5.5f, s->faces[0] - 6.0f, s->stand.x, s->faces[0] + 0.3f);
            dev_.camera = cam;
            break;
        }
        case 33: {  // the apartment, by day (Level.cpp, AddApartment)
            const glm::vec3 O{kApartmentX, kApartmentFloor, 0.0f};
            auto            look = [&](const glm::vec3& eye, const glm::vec3& target) {
                char cam[160];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
                dev_.camera = cam;
            };
            if (at(0.0f)) sim_.TeleportPlayer({-2.5f, 0.0f, 4.6f}, 0.0f);  // before the blue pad
            if (lt < 2.0f) {
                dev_.camera.clear();
                if (lt > 0.3f && sim_.PortalTrips() == 0) {
                    c.move = {0.0f, 1.0f};
                    c.walk = true;
                }
            } else if (lt < 8.0f) {  // out of the hall into the room
                look(O + glm::vec3(5.0f, 1.65f, 3.4f), O + glm::vec3(6.3f, 1.0f, -0.5f));
                if (lt > 2.5f && lt < 5.0f) {
                    c.move = {0.0f, 1.0f};
                    c.walk = true;
                }
            } else if (lt < 15.0f) {  // up onto the kitchen island, from standing
                if (at(8.0f)) sim_.TeleportPlayerTo("apartment_island");
                look(O + glm::vec3(4.6f, 1.7f, 3.35f), O + glm::vec3(2.4f, 0.9f, 3.3f));
                c.jump = at(9.0f);
            } else if (lt < 22.0f) {  // the pistol in the living room, aimed on the move
                if (at(15.0f)) {
                    sim_.TeleportPlayer(O + glm::vec3(6.5f, 0.0f, 0.8f), 0.0f);
                    sim_.GiveWeapon(*p, WeaponModel::Pistol, true);
                }
                look(O + glm::vec3(4.6f, 1.75f, 5.6f), O + glm::vec3(6.5f, 1.1f, 2.8f));
                c.aim = lt > 16.2f && lt < 21.5f;
                if (lt > 16.8f && lt < 19.0f) {
                    c.move = {0.0f, 1.0f};
                    c.walk = true;
                }
            } else if (lt < 28.0f) {  // walked into the balcony's glass: held by it
                if (at(22.0f)) sim_.TeleportPlayerTo("apartment_balcony");
                look(O + glm::vec3(1.2f, 1.9f, 5.6f), O + glm::vec3(2.6f, 1.0f, 8.3f));
                if (lt > 22.5f && lt < 25.5f) {
                    c.move = {0.0f, 1.0f};
                    c.walk = true;
                }
            } else {  // down the hall to the exit pad, and back at the test level
                if (at(28.0f)) sim_.TeleportPlayerTo("apartment_hall");
                dev_.camera.clear();
                if (lt > 28.4f && sim_.LastPortal() != "apartment_exit") {
                    c.move = {0.0f, 1.0f};
                    c.walk = true;
                }
            }
            if (at(33.85f)) {
                std::printf("## places apartment: %d trip(s), last %s, feet (%.1f, %.2f, %.1f)\n", sim_.PortalTrips(), sim_.LastPortal().c_str(), p->Position().x, p->Position().y,
                            p->Position().z);
                std::fflush(stdout);
            }
            break;
        }
        case 34: {  // the night yard: in through the drain pipe (Level.cpp, AddNightYard)
            const glm::vec3 O{kNightYardX, 0.0f, kNightYardZ};
            auto            look = [&](const glm::vec3& eye, const glm::vec3& target) {
                char cam[160];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
                dev_.camera = cam;
            };
            dev_.camera.clear();
            if (at(0.0f)) sim_.TeleportPlayer({2.5f, 0.0f, 4.6f}, 0.0f);  // before the green pad
            if (lt < 2.0f) {
                if (lt > 0.3f && sim_.PortalTrips() == 0) {
                    c.move = {0.0f, 1.0f};
                    c.walk = true;
                }
            } else if (lt < 14.0f) {  // crouched through the pipe (cut short halfway along)
                if (at(2.0f)) sim_.TeleportPlayer(O + glm::vec3(0.0f, 0.0f, -1.2f), 0.0f);
                if (at(8.0f)) sim_.TeleportPlayer(O + glm::vec3(0.0f, 0.0f, 8.5f), 0.0f);
                const float z = p->Position().z - O.z;
                crouchToggle_ = lt > 2.3f && z < 13.3f;
                if (lt > 2.6f && z < 14.6f) c.move = {0.0f, 1.0f};
            } else if (lt < 17.0f) {  // night vision off for a moment: the yard by its lamps alone
                if (at(14.2f) || at(16.6f)) render_.ToggleNightVision();
            } else if (lt < 23.0f) {  // up onto the 40 ft container lying across
                if (at(17.0f)) sim_.TeleportPlayer(O + glm::vec3(6.0f, 0.0f, 17.6f), 0.0f);
                look(O + glm::vec3(1.0f, 3.4f, 12.5f), O + glm::vec3(6.0f, 1.8f, 19.0f));
                c.jump = at(17.8f);
            } else {  // into the open container, past its doors
                if (at(23.0f)) sim_.TeleportPlayerTo("night_container");
                if (lt > 23.4f && lt < 27.6f) {
                    c.move = {0.0f, 1.0f};
                    c.walk = true;
                }
            }
            if (at(13.9f) || at(22.9f) || at(28.85f)) {
                std::printf("## places night yard at %.1f s: feet (%.1f, %.2f, %.1f), crouched %d, %s, night %d, vision %d, lamps %d\n", lt, p->Position().x - O.x,
                            p->Position().y, p->Position().z - O.z, p->Crouched() ? 1 : 0, ToString(p->State()), render_.Night() ? 1 : 0, render_.NightVision() ? 1 : 0,
                            render_.LampsLit());
                std::fflush(stdout);
            }
            break;
        }
        case 35: {  // the fridge, the coffee machine and its mug, the bag and the loot (sim/Interactables.cpp)
            const glm::vec3 O{kApartmentX, kApartmentFloor, 0.0f};
            auto            look = [&](const glm::vec3& eye, const glm::vec3& target) {
                char cam[160];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", O.x + eye.x, O.y + eye.y, O.z + eye.z, O.x + target.x, O.y + target.y, O.z + target.z);
                dev_.camera = cam;
            };
            auto stand = [&](const glm::vec3& feet, const glm::vec3& facing) { sim_.TeleportPlayer(O + feet, YawOf(Flatten(facing - feet))); };
            if (lt < 4.0f) {  // the fridge
                if (at(0.0f)) stand({1.25f, 0.0f, 0.85f}, {0.65f, 1.2f, 0.60f});
                look({2.9f, 1.6f, 2.2f}, {0.7f, 1.2f, 0.5f});
                c.interact = at(0.8f);
            } else if (lt < 11.8f) {  // the coffee machine, then the mug it made
                if (at(4.0f)) stand({1.15f, 0.0f, 3.86f}, {0.46f, 1.23f, 3.86f});
                look({2.5f, 1.6f, 5.0f}, {0.5f, 1.1f, 3.86f});
                c.interact = at(4.6f) || at(9.8f);
            } else if (lt < 18.0f) {  // two sips, and the mug is put down
                if (at(11.8f)) sim_.TeleportPlayer(O + glm::vec3(3.2f, 0.0f, 4.6f), 0.0f);
                look({3.2f, 1.6f, 6.5f}, {3.2f, 1.45f, 4.6f});
                c.interact = at(12.4f) || at(14.8f);
                c.drop     = at(17.2f);
            } else if (lt < 21.0f) {  // the bag, on the bench
                if (at(18.0f)) stand({0.95f, 0.0f, 5.25f}, {0.20f, 0.69f, 5.25f});
                look({2.4f, 1.6f, 6.3f}, {0.4f, 0.9f, 5.25f});
                c.interact = at(18.6f);
            } else {  // a watch into the bag, then a walk with the bag on
                if (at(21.0f)) stand({1.25f, 0.0f, 3.45f}, {2.25f, 0.93f, 3.45f});
                look({0.9f, 1.7f, 5.6f}, {1.9f, 1.0f, 3.2f});
                c.interact = at(21.6f);
                if (lt > 24.2f && lt < 26.2f) {
                    c.move = {0.0f, -1.0f};
                    c.walk = true;
                }
            }
            if (at(26.85f)) {
                const int bag = p->WornBag();
                std::printf("## items: opened %d, started %d, made %d, took mug %d, drank %d, wore %d, looted %d (bag holds %d worth %d), mission step %d of %d\n",
                            sim_.Happened("opened", "fridge"), sim_.Happened("started"), sim_.Happened("made"), sim_.Happened("took", "mug"), sim_.Happened("drank"),
                            sim_.Happened("wore"), sim_.Happened("looted"), bag >= 0 ? sim_.Props()[static_cast<size_t>(bag)].stowed : -1,
                            bag >= 0 ? sim_.Props()[static_cast<size_t>(bag)].stowedValue : -1, sim_.CurrentMission().at, static_cast<int>(sim_.CurrentMission().steps.size()));
                std::fflush(stdout);
            }
            break;
        }
        case 91: {  // the heavy duffel (loot_bag): put on at the bench, seen from behind, then walked, jogged and run on the track
            const glm::vec3 O{kApartmentX, kApartmentFloor, 0.0f};
            auto            look = [&](const glm::vec3& eye, const glm::vec3& target) {
                char cam[160];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
                dev_.camera = cam;
            };
            if (lt < 3.0f) {  // on the bench; the key puts it on
                if (at(0.0f)) sim_.TeleportPlayer(O + glm::vec3(0.95f, 0.0f, 5.25f), YawOf(Flatten(glm::vec3(0.20f, 0.69f, 5.25f) - glm::vec3(0.95f, 0.0f, 5.25f))));
                look(O + glm::vec3(2.4f, 1.6f, 6.3f), O + glm::vec3(0.4f, 0.9f, 5.25f));
                c.interact = at(0.6f);
            } else if (lt < 7.0f) {  // on the back, standing: seen from behind, then from the side
                const glm::vec3 back = p->Position() - p->Forward() * 1.6f + glm::vec3(0.0f, 1.55f, 0.0f);
                const glm::vec3 side = p->Position() + glm::cross(p->Forward(), kUp) * 1.5f - p->Forward() * 0.4f + glm::vec3(0.0f, 1.4f, 0.0f);
                look(lt < 5.0f ? back : side, p->Position() + glm::vec3(0.0f, 1.15f, 0.0f));
            } else if (lt < 21.5f) {  // on the track: walk, jog, run (the camera behind, close)
                if (at(7.0f)) sim_.TeleportPlayerTo("track");
                dev_.camera = "back34";
                if (lt > 7.5f && lt < 20.5f) {
                    c.move   = {0.0f, 1.0f};
                    c.walk   = lt < 11.5f;
                    c.sprint = lt > 16.0f;
                }
            } else {  // taken off: it lies on the ground
                dev_.camera = "front34";
                c.drop      = at(21.8f);
            }
            if (at(6.9f) || at(23.9f)) {
                const int bag = p->WornBag();
                std::printf("## duffel at %.1f s: worn %d, wore %d, dropped %d\n", lt, bag, sim_.Happened("wore", "loot_bag"), sim_.Happened("dropped_bag"));
                std::fflush(stdout);
            }
            break;
        }
        case 95: {  // cover's shoulder: out of the right end, then the left, then off the wall
            struct Beat {
                float       from;
                const char* what;
            };
            static const Beat beats[] = {{0.0f, "rifle, parede de 2,2 m"},
                                         {1.5f, "Q: costas na parede"},
                                         {3.0f, "olha para a direita"},
                                         {4.5f, "mirar: sai pela direita, camera no ombro direito"},
                                         {7.0f, "soltou"},
                                         {8.5f, "olha para a esquerda"},
                                         {10.0f, "mirar: sai pela esquerda, camera no ombro esquerdo"},
                                         {12.5f, "soltou"},
                                         {14.0f, "Q: sai da parede, camera volta ao ombro direito"}};
            const char* what = beats[0].what;
            for (const Beat& b : beats) {
                if (lt >= b.from) what = b.what;
            }
            caption_ = std::string(kSegments[index].caption) + "   |   " + what;
            if (at(0.05f)) {
                sim_.TeleportPlayerTo("cover2_2");
                sim_.Camera().SetAngles(kPi, -0.12f);
                sim_.GiveWeapon(*p, WeaponModel::Rifle, true);
            }
            c.cover = at(1.5f) || at(14.0f);
            if (lt >= 3.0f && lt < 3.6f) c.move = {1.0f, 0.0f};
            if (lt >= 8.5f && lt < 9.3f) c.move = {-1.0f, 0.0f};
            c.aim = (lt >= 4.5f && lt < 7.0f) || (lt >= 10.0f && lt < 12.5f);
            if ((lt >= 5.5f && lt < 6.7f) || (lt >= 11.0f && lt < 12.2f)) c.fire = taps(0.4f);
            if (at(6.5f) || at(12.0f) || at(16.5f)) {
                std::printf("## shoulder %.1f s: in cover %d, looks %s, peek %d, camera shoulder %+.2f m%c", lt, p->InCover() ? 1 : 0, p->Cover().side == 1 ? "right" : "left",
                            p->Cover().phase == CoverPhase::Peek ? 1 : 0, sim_.Camera().Shoulder(), 10);
            }
            break;
        }
        case 98:     // footsteps by ground: the terrain demo's painted layers walked to one after another
        case 100: {  // ... the ground sounds level's patches, in the file's order
            static const char* kPt[kGrounds] = {"concreto", "asfalto", "piso", "madeira", "metal", "grama", "terra", "lama", "cascalho", "areia", "carpete", "poca", "neve", "folhas"};
            static std::vector<glm::vec2>   stops;
            static std::vector<std::string> layerOf;
            static float                    stopFrom = 0.0f;
            static int                      stepsAt[kGrounds] = {};
            const glm::vec3                 feet = p->Position();
            const glm::vec2                 at2{feet.x, feet.z};
            ThirdPersonCamera&              cam = sim_.Camera();
            if (tourPick_ < 0) {
                // Where each layer is painted alone (weight 0.85 or more; a layer never that much
                // alone, where it is most), on ground a person walks (under 25 degrees; 33 for a layer
                // only on slopes, as rock), clear of trees and rocks, anywhere on the field; walked
                // in turn, each the nearest to the one before.
                tourPick_ = 0, stopFrom = lt, stops.clear(), layerOf.clear();
                for (int g = 0; g < kGrounds; ++g) stepsAt[g] = soundDirector_.stepsOn[g];
                const Level& L = sim_.GetLevel();
                if (tourSegment_ == 100) {
                    // Each patch's middle, in the file's order (the rows go back and forth).
                    for (const LevelHeightfield& f : L.fields) {
                        const float w = static_cast<float>(f.columns - 1) * f.spacing, d = static_cast<float>(f.rows - 1) * f.spacing;
                        stops.push_back({f.corner.x + 0.5f * w, f.corner.y + 0.5f * d});
                        layerOf.push_back(f.layers.empty() ? std::string("?") : f.layers[0].role);
                    }
                } else if (!L.fields.empty() && L.fields[0].weights) {
                    const LevelHeightfield& f = L.fields[0];
                    const float             sizeX = static_cast<float>(f.columns - 1) * f.spacing, sizeZ = static_cast<float>(f.rows - 1) * f.spacing;
                    auto                    clear = [&](float x, float z, float steep) {
                        if (!f.Covers(x - 1.0f, z - 1.0f) || !f.Covers(x + 1.0f, z + 1.0f)) return false;
                        if (std::abs(f.Height(x + 1.0f, z) - f.Height(x - 1.0f, z)) > steep || std::abs(f.Height(x, z + 1.0f) - f.Height(x, z - 1.0f)) > steep) return false;
                        for (const LevelBox& b : L.boxes)
                            if (std::abs(b.center.x - x) < b.half.x + 0.8f && std::abs(b.center.z - z) < b.half.z + 0.8f) return false;
                        return true;
                    };
                    std::vector<std::pair<glm::vec2, std::string>> found;
                    for (int k = 0; k < static_cast<int>(f.layers.size()); ++k) {
                        float     best = 1e9f, most = 0.0f;
                        glm::vec2 where{0.0f}, mostAt{0.0f};
                        for (float z = f.corner.y + 1.0f; z <= f.corner.y + sizeZ - 1.0f; z += 1.0f) {
                            for (float x = f.corner.x + 1.0f; x <= f.corner.x + sizeX - 1.0f; x += 1.0f) {
                                const float w = TerrainWeights(f, x, z)[static_cast<size_t>(k)];
                                if (w < 0.5f) continue;
                                const float d = glm::length(glm::vec2(x, z) - at2);
                                if (w >= 0.85f && d < best && clear(x, z, 0.9f)) best = d, where = {x, z};
                                else if (best > 1e8f && w > most && clear(x, z, 1.3f)) most = w, mostAt = {x, z};
                            }
                        }
                        if (best < 1e8f) found.push_back({where, f.layers[static_cast<size_t>(k)].role});
                        else if (most > 0.0f) found.push_back({mostAt, f.layers[static_cast<size_t>(k)].role});
                        else std::printf("## footsteps: layer %s: nowhere to walk on it%c", f.layers[static_cast<size_t>(k)].role.c_str(), 10);
                    }
                    glm::vec2 from = at2;
                    while (!found.empty()) {
                        size_t next = 0;
                        for (size_t i = 1; i < found.size(); ++i)
                            if (glm::length(found[i].first - from) < glm::length(found[next].first - from)) next = i;
                        stops.push_back(found[next].first), layerOf.push_back(found[next].second);
                        from = found[next].first;
                        found.erase(found.begin() + static_cast<std::ptrdiff_t>(next));
                    }
                }
                std::printf("## footsteps: %zu painted layers to walk on%c", stops.size(), 10);
            }
            auto steps = [&] {
                std::string s;
                for (int g = 0; g < kGrounds; ++g)
                    if (const int n = soundDirector_.stepsOn[g] - stepsAt[g]) s += std::string(s.empty() ? "" : ", ") + kPt[g] + " " + std::to_string(n);
                return s.empty() ? std::string("nenhum") : s;
            };
            if (tourPick_ < static_cast<int>(stops.size())) {
                const glm::vec2 goal = stops[static_cast<size_t>(tourPick_)];
                if (glm::length(goal - at2) < (tourSegment_ == 100 ? 0.6f : 1.0f) || lt > stopFrom + 20.0f) {
                    std::printf("## footsteps: layer %s %s at %.1f s, under the feet %s; steps so far: %s%c", layerOf[static_cast<size_t>(tourPick_)].c_str(),
                                glm::length(goal - at2) < 1.0f ? "reached" : "not reached", lt, Info(SoundDirector::GroundUnder(sim_, feet)).name, steps().c_str(), 10);
                    ++tourPick_, stopFrom = lt;
                } else {
                    const glm::vec2 to2 = goal - at2;
                    const glm::vec3 to  = glm::normalize(glm::vec3(to2.x, 0.0f, to2.y));
                    cam.SetAngles(cam.Yaw() + glm::clamp(AngleDiff(YawOf(to), cam.Yaw()), -1.6f / 60.0f, 1.6f / 60.0f), -0.12f);
                    c.move = {glm::dot(to, cam.FlatRight()), glm::dot(to, cam.FlatForward())};
                    c.walk = tourSegment_ == 100 || lt - stopFrom < 4.0f;  // walking to it, running the rest of the way (the patches: walked)
                }
            }
            shoveText_ = std::string("pisando em: ") + kPt[static_cast<int>(SoundDirector::GroundUnder(sim_, feet))] + "   |   passos: " + steps();
            if (tourSegment_ == 100 && tourPick_ >= 0 && tourPick_ < static_cast<int>(layerOf.size()))
                shoveText_ = std::to_string(tourPick_ + 1) + "/" + std::to_string(layerOf.size()) + "  " + layerOf[static_cast<size_t>(tourPick_)].substr(7) + "   |   " + shoveText_;
            shoveUntil_ = t + 0.02f;
            break;
        }
        case 97: {  // the terrain made in Blender: the path walked, a turn round, into a tree
            // The path's first bends (tools/blender/make_terrain_demo.py PATH, in game axes).
            static const glm::vec2 kWay[] = {{-22.0f, 18.0f}, {-12.0f, 12.0f}, {-2.0f, 9.0f}};
            constexpr int          kWays = static_cast<int>(sizeof(kWay) / sizeof(kWay[0])), kRoundAt = 2;
            constexpr float        kRound = 10.0f, kPush = 6.0f;  // s for the turn round; s walking into the tree
            static float           roundFrom = -1.0f, pushFrom = -1.0f;
            static glm::vec3       trunk{0.0f};
            static float           trunkR = 0.0f;
            if (tourPick_ < 0) tourPick_ = 0, roundFrom = -1.0f, pushFrom = -1.0f;
            ThirdPersonCamera& cam  = sim_.Camera();
            const glm::vec3    feet = p->Position();
            const glm::vec2    at2{feet.x, feet.z};
            const char*        what = "a trilha entre os morros";
            if (tourPick_ < kWays && glm::length(kWay[tourPick_] - at2) < 1.2f) {
                std::printf("## terrain walk: bend %d reached at %.1f s%c", tourPick_, lt, 10);
                ++tourPick_;
                if (tourPick_ == kRoundAt + 1) roundFrom = lt;
            }
            const bool turning = roundFrom >= 0.0f && lt < roundFrom + kRound;
            auto       head    = [&](glm::vec2 goal) {
                const glm::vec2 to2  = goal - at2;
                const glm::vec3 to   = glm::normalize(glm::vec3(to2.x, 0.0f, to2.y));
                const float     turn = AngleDiff(YawOf(to), cam.Yaw());
                cam.SetAngles(cam.Yaw() + glm::clamp(turn, -1.6f / 60.0f, 1.6f / 60.0f), -0.12f);
                c.move = {glm::dot(to, cam.FlatRight()), glm::dot(to, cam.FlatForward())};
                c.walk = true;
            };
            if (turning) {
                what = "uma volta: grama pintada, samambaias, arvores e pedras nos morros";
                cam.SetAngles(cam.Yaw() + 2.0f * kPi / (kRound * 60.0f), -0.06f);
            } else if (tourPick_ < kWays) {
                head(kWay[tourPick_]);
            } else {
                if (pushFrom < 0.0f) {  // the nearest painted tree's post (world/SceneFormat.cpp PaintedPlantBody)
                    pushFrom = lt;
                    float best = 1e9f;
                    for (const LevelBox& b : sim_.GetLevel().boxes) {
                        const float d = glm::length(glm::vec2(b.center.x, b.center.z) - at2);
                        if (b.shape == BoxShape::Cylinder && !b.visible && b.collide && d < best) best = d, trunk = b.center, trunkR = b.half.x;
                    }
                    std::printf("## terrain walk: into the tree at (%.1f, %.1f), post %.2f m, %.1f m away%c", trunk.x, trunk.z, trunkR, best, 10);
                }
                what = "andando contra uma arvore pintada: o tronco segura";
                if (lt < pushFrom + kPush) head({trunk.x, trunk.z});
                if (at(pushFrom + kPush - 0.1f))
                    std::printf("## terrain walk: against the tree, feet %.2f m from its middle (post %.2f m)%c", glm::length(glm::vec2(trunk.x, trunk.z) - at2), trunkR, 10);
            }
            if (std::floor(lt / 4.0f) != std::floor(tourPrev_ / 4.0f))
                std::printf("## terrain walk: %.0f s at (%.1f, %.2f, %.1f), speed %.2f m/s, heading for bend %d%c", lt, feet.x, feet.y, feet.z, glm::length(Flatten(p->Velocity())), tourPick_, 10);
            char line[240] = "";
            if (const NatureRender* nr = render_.Nature()) {
                const auto n = nr->LastFrame();
                std::snprintf(line, sizeof line, " | plantas %d de %d, grama %zu de %zu", n.drawn, n.plants, n.coverDrawn, n.cover);
            }
            shoveText_  = std::string(what) + line;
            shoveUntil_ = t + 0.02f;
            break;
        }
        case 96: {  // the camera held by hand
            struct Beat {
                float       from;
                const char* what;
            };
            static const Beat beats[] = {{0.0f, "parado"},  {3.0f, "andando"},           {7.0f, "correndo"},
                                         {11.0f, "sprint"}, {15.0f, "mirando, parado"},  {18.0f, "mirando, andando"},
                                         {21.0f, "queda de 1,2 m"}, {24.0f, "correndo, movimento desligado"}};
            const char* what = beats[0].what;
            for (const Beat& b : beats) {
                if (lt >= b.from) what = b.what;
            }
            caption_ = std::string(kSegments[index].caption) + "   |   " + what;
            ThirdPersonCamera& cam = sim_.Camera();
            if (at(0.05f)) {
                sim_.TeleportPlayerTo("track");
                sim_.GiveWeapon(*p, WeaponModel::Rifle, true);
            }
            cam.tuning.motion = lt < 24.0f;
            if (lt >= 3.0f && lt < 15.0f) c.move = {0.0f, 1.0f};
            c.walk   = lt >= 3.0f && lt < 7.0f;
            c.sprint = lt >= 11.0f && lt < 15.0f;
            c.aim    = lt >= 15.0f && lt < 21.0f;
            if (lt >= 18.0f && lt < 21.0f) c.move = {0.0f, 1.0f}, c.walk = true;
            if (at(21.0f)) sim_.TeleportPlayer(p->Position() + kUp * 1.2f, p->Yaw());
            if (lt >= 24.0f && lt < 29.5f) c.move = {0.0f, 1.0f};
            // Halfway through each part: how far the view drifts and the camera dips now.
            for (const float m : {2.0f, 5.0f, 9.0f, 13.0f, 17.0f, 20.0f, 21.4f, 27.0f}) {
                if (at(m)) {
                    std::printf("## camera %.1f s (%s): %.2f m/s, drift %+.3f %+.3f deg, dip %+.1f mm, side %+.1f mm%c", lt, what, glm::length(Flatten(p->Velocity())), Degrees(cam.SwayYaw()),
                                Degrees(cam.SwayPitch()), cam.Bob().y * 1000.0f, cam.Bob().x * 1000.0f, 10);
                }
            }
            if (lt >= 29.9f) cam.tuning.motion = true;
            break;
        }
        case 94: {  // every bag of the pack on the night yard's workbench: each put on, seen from behind, put down
            const glm::vec3                 yard{kNightYardX, 0.0f, kNightYardZ};
            const std::vector<std::string>& models = PropLibrary::BagModels();
            if (lt < 3.0f) {
                if (at(0.0f)) sim_.TeleportPlayer(yard + glm::vec3(0.0f, 0.0f, 47.5f), 0.0f);
                char cam[160];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", yard.x, 2.6f, yard.z + 47.2f, yard.x, 1.0f, yard.z + 51.0f);
                dev_.camera = cam;
                break;
            }
            const int   n  = std::min(static_cast<int>((lt - 3.0f) / 4.5f), static_cast<int>(models.size()) - 1);
            const float t0 = 3.0f + 4.5f * static_cast<float>(n);
            int         bag = -1;
            for (size_t i = 0; i < sim_.Props().size(); ++i) {
                const Prop& pr = sim_.Props()[i];
                if (pr.def.model == models[static_cast<size_t>(n)] && pr.def.bag > 0 && !pr.inBag &&
                    glm::length(Flatten(sim_.Physics().GetPose(pr.body).pos - yard)) < 80.0f) bag = static_cast<int>(i);
            }
            if (bag < 0) break;
            const glm::vec3 bp   = sim_.Physics().GetPose(sim_.Props()[static_cast<size_t>(bag)].body).pos;
            const float     side = (bp.z - yard.z) < 51.0f ? -1.0f : 1.0f;
            if (at(t0)) {
                const glm::vec3 feet{bp.x, 0.0f, bp.z + side * 0.95f};
                sim_.TeleportPlayer(feet, YawOf(Flatten(bp - feet)));
            }
            if (lt < t0 + 2.0f) {
                char cam[160];
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", bp.x + 1.6f, 1.7f, bp.z + side * 1.6f, bp.x, 1.0f, bp.z);
                dev_.camera = cam;
                c.interact = at(t0 + 0.5f);
            } else {
                const glm::vec3 back = p->Position() - p->Forward() * 1.6f + glm::vec3(0.0f, 1.55f, 0.0f);
                char            cam[160];
                const glm::vec3 to = p->Position() + glm::vec3(0.0f, 1.15f, 0.0f);
                std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", back.x, back.y, back.z, to.x, to.y, to.z);
                dev_.camera = cam;
                c.drop = at(t0 + 4.2f);
            }
            if (at(t0 + 4.0f)) {
                std::printf("## bag %d %s: worn %d\n", n, models[static_cast<size_t>(n)].c_str(), p->WornBag());
                std::fflush(stdout);
            }
            break;
        }
        case 92: {  // the four cars of the vehicle pack, each: walked up to, got in, door shut, got out
            static const char* kNew[] = {"sedan", "coupe", "suv_large", "pickup_large"};
            constexpr float    kEach  = 13.0f;
            const int          n      = std::min(static_cast<int>(lt / kEach), 3);
            const float        pt     = lt - static_cast<float>(n) * kEach;
            Car*               it     = nullptr;
            if (const auto* m = sim_.GetLevel().FindMarker(std::string("car_") + kNew[n])) {
                float d = 6.0f;
                for (auto& k : sim_.Cars()) {
                    const float dist = glm::length(Flatten(k->vehicle.Origin().pos - m->pos));
                    if (dist < d) d = dist, it = k.get();
                }
            }
            if (!it) break;
            if (at(static_cast<float>(n) * kEach)) {
                const glm::vec3 start = it->vehicle.ToWorld({it->model->wheelCentre[0].x + 1.3f, 0.0f, -2.5f});
                sim_.TeleportPlayer({start.x, 0.0f, start.z}, 0.0f);
            }
            char            cam[160];
            const glm::vec3 eye = it->vehicle.ToWorld({3.4f, 1.8f, 2.8f}), target = it->vehicle.ToWorld({0.9f, 1.0f, -0.3f});
            std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
            dev_.camera = cam;
            c.vehicle   = at(static_cast<float>(n) * kEach + 0.5f) || at(static_cast<float>(n) * kEach + 8.0f);
            if (at(static_cast<float>(n) * kEach + 7.9f) || at(static_cast<float>(n) * kEach + 12.9f)) {
                std::printf("## new car %s at %.1f s: phase %d, driving %d\n", kNew[n], pt, static_cast<int>(p->VehiclePhase()), p->Driving() ? 1 : 0);
                std::fflush(stdout);
            }
            break;
        }
        default:  // knocked down, and up again
            c.ragdoll = at(1.0f);
            break;
    }
    c.crouch  = crouchToggle_;
    tourPrev_ = lt;
    return c;
}

// ------------------------------------------------------------------------------------------
// Gallery: one pose per stage, each captured to <LOCO_CAPTURE>/<nn>_<name>.png, then the app
// closes. Every stage starts from a fresh level so the stages cannot influence each other.
// ------------------------------------------------------------------------------------------
namespace {
struct GalleryStage {
    const char* name;
    int         weapon   = 0;      // 0 none, 1 pistol, 2 rifle
    bool        can      = false;  // a can in the other hand
    bool        crate    = false;  // carrying a crate with both hands
    bool        crouch = false, aim = false, fire = false, sprint = false, walk = false;
    glm::vec2   move{0.0f};
    const char* camera  = "front34";
    const char* special = "";     // "wall", "draw", "holster", "pickup", "ragdoll", "getup", "turn", "stop"
    float       hold    = 1.8f;    // seconds in the pose before the capture
};

const GalleryStage kGallery[] = {
    {.name = "idle"},
    {.name = "andar", .walk = true, .move = {0.0f, 1.0f}},
    {.name = "trote", .move = {0.0f, 1.0f}},
    {.name = "corrida", .sprint = true, .move = {0.0f, 1.0f}},
    {.name = "parando_da_corrida", .sprint = true, .move = {0.0f, 1.0f}, .special = "stop", .hold = 1.6f},
    {.name = "agachado_parado", .crouch = true},
    {.name = "agachado_andando", .crouch = true, .move = {0.0f, 1.0f}},
    {.name = "pistola_guardada_sacando", .weapon = 1, .special = "draw", .hold = 0.2f},
    {.name = "pistola_baixa", .weapon = 1},
    {.name = "pistola_mirando", .weapon = 1, .aim = true},
    {.name = "pistola_mirando_lado", .weapon = 1, .aim = true, .camera = "side"},
    {.name = "pistola_atirando", .weapon = 1, .aim = true, .fire = true, .camera = "side"},
    {.name = "pistola_mirando_agachado", .weapon = 1, .crouch = true, .aim = true},
    {.name = "pistola_mirando_andando_lado", .weapon = 1, .aim = true, .move = {1.0f, 0.0f}},
    {.name = "pistola_mirando_recuando", .weapon = 1, .aim = true, .move = {0.0f, -1.0f}},
    {.name = "pistola_mirando_diagonal_frente", .weapon = 1, .aim = true, .move = {0.7f, 0.7f}},
    {.name = "pistola_mirando_diagonal_tras", .weapon = 1, .aim = true, .move = {-0.7f, -0.7f}},
    {.name = "pistola_agachado_andando_lado", .weapon = 1, .crouch = true, .aim = true, .move = {1.0f, 0.0f}},
    {.name = "pistola_trote_sem_mirar", .weapon = 1, .move = {0.0f, 1.0f}},
    {.name = "pistola_com_lata_mirando", .weapon = 1, .can = true, .aim = true},
    {.name = "pistola_com_lata_agachado", .weapon = 1, .can = true, .crouch = true, .aim = true},
    {.name = "pistola_na_parede", .weapon = 1, .aim = true, .camera = "side", .special = "wall"},
    {.name = "rifle_baixo", .weapon = 2},
    {.name = "rifle_mirando", .weapon = 2, .aim = true},
    {.name = "rifle_mirando_lado", .weapon = 2, .aim = true, .camera = "side"},
    {.name = "rifle_atirando", .weapon = 2, .aim = true, .fire = true, .camera = "side"},
    {.name = "rifle_mirando_agachado", .weapon = 2, .crouch = true, .aim = true},
    {.name = "rifle_mirando_andando_lado", .weapon = 2, .aim = true, .move = {-1.0f, 0.0f}},
    {.name = "rifle_mirando_correndo_diagonal", .weapon = 2, .aim = true, .sprint = true, .move = {-0.7f, 0.7f}},
    {.name = "rifle_agachado_recuando", .weapon = 2, .crouch = true, .aim = true, .move = {0.0f, -1.0f}},
    {.name = "rifle_trote_sem_mirar", .weapon = 2, .move = {0.0f, 1.0f}},
    {.name = "rifle_corrida", .weapon = 2, .sprint = true, .move = {0.0f, 1.0f}},
    {.name = "rifle_com_lata_mirando", .weapon = 2, .can = true, .aim = true},
    {.name = "rifle_na_parede", .weapon = 2, .aim = true, .camera = "side", .special = "wall"},
    {.name = "carregando_caixote", .crate = true, .walk = true, .move = {0.0f, 1.0f}},
    {.name = "carregando_caixote_parado", .crate = true, .camera = "side"},
    {.name = "pegando_do_chao", .camera = "side", .special = "pickup", .hold = 0.75f},
    {.name = "ragdoll", .special = "ragdoll", .hold = 1.6f},
};
constexpr int kGalleryCount = static_cast<int>(sizeof(kGallery) / sizeof(kGallery[0]));
constexpr float kPrepTime = 3.9f;  // items and weapon are picked up in this window
}  // namespace

PlayerControls GameLayer::GalleryControls(float dt) {
    PlayerControls c;
    // LOCO_GALLERY_ONLY=a,b: only the stages whose name contains one of the given pieces.
    if (galleryTime_ == 0.0f) {
        const std::string only = Env("LOCO_GALLERY_ONLY");
        auto wanted = [&](const char* name) {
            if (only.empty()) return true;
            std::stringstream parts(only);
            std::string       part;
            while (std::getline(parts, part, ',')) {
                if (!part.empty() && std::string(name).find(part) != std::string::npos) return true;
            }
            return false;
        };
        while (galleryStage_ < kGalleryCount && !wanted(kGallery[galleryStage_].name)) ++galleryStage_;
    }
    if (galleryStage_ >= kGalleryCount) {
        se::Application::Get().Close();
        return c;
    }
    const GalleryStage& g = kGallery[galleryStage_];
    Character*          p = &sim_.Player();
    auto spawn = [&](const PropDef& def, float height, float forward = 0.55f) {
        int idx = sim_.AddProp(def, {p->Position() + p->Forward() * forward + kUp * height, kQuatIdentity});
        if (height > 0.3f) sim_.Physics().SetKinematic(sim_.Props()[idx].body, true);
    };
    float prev = galleryTime_;
    galleryTime_ += dt;
    float t  = galleryTime_;
    auto  at = [&](float mark) { return prev < mark && t >= mark; };

    if (prev == 0.0f) {
        sim_.Reset();
        render_.Rebuild(sim_);
        p             = &sim_.Player();
        crouchToggle_ = false;
        const std::string forced = Env("LOCO_GALLERY_CAMERA");
        dev_.camera   = forced.empty() ? std::string(g.camera) : forced;
        galleryShot_.clear();
        return c;
    }
    // --- Preparation: pick things up through the real pick-up path ------------------------
    if (g.can && at(0.3f)) spawn(PropLibrary::Can(), 0.9f);
    if (g.can && at(0.5f)) c.interact = true;
    if (g.weapon != 0 && at(1.9f)) spawn(g.weapon == 1 ? PropLibrary::Pistol() : PropLibrary::Rifle(), 0.9f);
    if (g.weapon != 0 && at(2.1f)) c.interact = true;
    if (g.crate && at(1.9f)) spawn(PropLibrary::Crate(), 0.19f, 0.7f);
    if (g.crate && at(2.4f)) c.interact = true;
    std::string special = g.special;
    if (special == "draw" && at(3.4f)) c.equip = 0;  // holster first, the pose phase draws again
    if (special == "wall" && at(kPrepTime - 0.1f)) sim_.TeleportPlayer({4.8f, 0.0f, -9.75f + 0.72f}, kPi);
    if (t < kPrepTime) return c;

    // --- The pose --------------------------------------------------------------------------
    float lt = t - kPrepTime;
    c.crouch = crouchToggle_ = g.crouch;
    c.aim    = g.aim;
    c.sprint = g.sprint;
    c.walk   = g.walk;
    c.move   = g.move;
    if (g.fire) c.fire = lt > g.hold - 0.28f;  // a burst that is still kicking at the capture
    if (special == "stop" && lt > 1.25f) c.move = glm::vec2(0.0f);
    if (special == "draw" && prev - kPrepTime < 0.05f && lt >= 0.05f) c.equip = 1;
    if (special == "pickup" && prev - kPrepTime < 0.05f && lt >= 0.05f) {
        spawn(PropLibrary::Ball(), 0.12f, 0.75f);
        c.interact = false;
    }
    if (special == "pickup" && prev - kPrepTime < 0.15f && lt >= 0.15f) c.interact = true;
    if (special == "ragdoll" && prev - kPrepTime < 0.3f && lt >= 0.3f) c.ragdoll = true;
    if (lt >= g.hold && galleryShot_.empty()) {
        char name[160];
        std::snprintf(name, sizeof(name), "/%02d_%s.png", galleryStage_ + 1, g.name);
        galleryShot_ = dev_.captureDir + name;  // saved by RunDevHooks once this frame is on screen
    }
    return c;
}

// ------------------------------------------------------------------------------------------
// LOCO_DEMO=5: every weapon model, floating high over the level with the sky behind it, seen
// from its right side and three-quarters from the front left, then in the player's hand while
// aiming. LOCO_GALLERY_ONLY=pistol,smg limits it to the models whose id contains a piece.
namespace {
constexpr const char* kWeaponViews[] = {"side", "front34", "held"};
constexpr int         kWeaponViewCount = 3;

void WeaponBounds(WeaponModel model, glm::vec3& lo, glm::vec3& hi) {
    lo = glm::vec3(1e9f), hi = glm::vec3(-1e9f);
    for (const WeaponBakeChunk& c : WeaponBakes::Get(model).chunks) {
        for (size_t i = 0; i + 2 < c.vertices.size(); i += 8) {
            const glm::vec3 p(c.vertices[i], c.vertices[i + 1], c.vertices[i + 2]);
            lo = glm::min(lo, p), hi = glm::max(hi, p);
        }
    }
    if (lo.x > hi.x) {
        hi = PropLibrary::Weapon(model).shape.half;
        lo = -hi;
    }
}
}  // namespace

PlayerControls GameLayer::WeaponGalleryControls(float dt) {
    PlayerControls c;
    const std::vector<WeaponModel> models = Weapons::All();
    const int                      count  = static_cast<int>(models.size()) * kWeaponViewCount;
    if (galleryTime_ == 0.0f) {
        const std::string only = Env("LOCO_GALLERY_ONLY");
        auto wanted = [&](WeaponModel m) {
            if (only.empty()) return true;
            std::stringstream parts(only);
            std::string       part;
            while (std::getline(parts, part, ',')) {
                if (!part.empty() && part == Weapons::Id(m)) return true;
            }
            return false;
        };
        while (galleryStage_ < count && !wanted(models[galleryStage_ / kWeaponViewCount])) ++galleryStage_;
    }
    if (galleryStage_ >= count) {
        se::Application::Get().Close();
        return c;
    }
    const WeaponModel model = models[galleryStage_ / kWeaponViewCount];
    const int         view  = galleryStage_ % kWeaponViewCount;
    Character&        p     = sim_.Player();
    const float       prev  = galleryTime_;
    galleryTime_ += dt;

    if (weaponGalleryAt_.empty()) {
        // Once: every model in the air, one above the other 3 m apart (out of each other's
        // pictures), muzzles along world +Z.
        sim_.Reset();
        render_.Rebuild(sim_);
        // LOCO_GALLERY_EMPTY=1: the same pictures without the floating weapons, the background
        // that scripts/weapon_sheet.py subtracts to measure what each weapon covers.
        const bool      empty = Env("LOCO_GALLERY_EMPTY") == "1";
        const glm::vec3 base  = sim_.Player().Position() + kUp * 9.0f;
        for (size_t i = 0; i < models.size(); ++i) {
            const glm::vec3 at = base + kUp * (3.0f * static_cast<float>(i));
            if (!empty) {
                const int idx = sim_.AddProp(PropLibrary::Weapon(models[i]), {at, kQuatIdentity});
                sim_.Physics().SetKinematic(sim_.Props()[idx].body, true);
            }
            weaponGalleryAt_.push_back(at);
        }
    }
    if (prev == 0.0f) {
        galleryShot_.clear();
        glm::vec3 lo, hi;
        WeaponBounds(model, lo, hi);
        const glm::vec3 centre = weaponGalleryAt_[galleryStage_ / kWeaponViewCount] + 0.5f * (lo + hi);
        const float     len    = hi.z - lo.z;
        if (view == 2) {
            sim_.GiveWeapon(p, model, true);
            dev_.camera = "grip";
        } else {
            // Side: from the weapon's right (-X), muzzle to the right of the picture. Three
            // quarters: from its left, ahead and above.
            const glm::vec3 dir = view == 0 ? glm::vec3(-1.0f, 0.04f, 0.0f) : glm::normalize(glm::vec3(0.72f, 0.38f, 0.58f));
            const float     d   = std::max(0.34f, len * (view == 0 ? 0.86f : 0.95f));
            const glm::vec3 eye = centre + glm::normalize(dir) * d;
            char            cam[200];
            std::snprintf(cam, sizeof(cam), "look:%.4f,%.4f,%.4f,%.4f,%.4f,%.4f", eye.x, eye.y, eye.z, centre.x, centre.y, centre.z);
            dev_.camera = cam;
        }
        return c;
    }
    const float hold = view == 2 ? 2.2f : 0.25f;
    if (view == 2) c.aim = galleryTime_ > 0.7f;
    if (galleryTime_ >= hold && galleryShot_.empty()) {
        char name[160];
        std::snprintf(name, sizeof(name), "/%02d_%s_%s.png", galleryStage_ / kWeaponViewCount + 1, Weapons::Id(model), kWeaponViews[view]);
        galleryShot_ = dev_.captureDir + name;
    }
    return c;
}

// ------------------------------------------------------------------------------------------
void GameLayer::HandleEvents() {
    auto& dbg = se::DebugRenderer::Get();
    // A round's whole way, leg after leg (Shot, then a Pass for each thing it went through), drawn
    // as one trail (world/Tracers.h) once the next round's way begins or the events end.
    std::vector<glm::vec3> trail;
    float                  trailSpeed = 0.0f;
    bool                   trailTracer = false;
    auto                   lay = [&] {
        if (trail.size() >= 2) render_.Trails().Add(trail, trailSpeed, trailTracer);
        trail.clear();
    };
    for (const auto& e : sim_.Events()) {
        if (e.type == SimEvent::Shot) lay();
        switch (e.type) {
            case SimEvent::Shot:
                if (gTourAiming && e.character == 0) {
                    ++gTourShots;
                    const glm::vec3 d = glm::normalize(e.b - e.a);
                    const float     u = glm::dot(gTourAim - e.a, d);
                    std::printf("## tour round at %.2f s: aimed at (%.2f, %.2f, %.2f), its line passes it by %.3f m (first leg ends at %.2f, %.2f, %.2f)\n", sim_.Time(), gTourAim.x, gTourAim.y,
                                gTourAim.z, glm::distance(gTourAim, e.a + d * u), e.b.x, e.b.y, e.b.z);
                }
                if (dev_.showShots) {
                    dbg.DrawPersistentLine(e.a, e.b, {1.0f, 0.86f, 0.45f}, 0.07f);
                    dbg.DrawPersistentSphere(e.a, 0.05f, {1.0f, 0.75f, 0.25f}, 0.05f, 6);
                }
                lastShotDir_ = e.normal;
                render_.Fx().Muzzle(e.a, e.normal, 1.0f);
                {
                    // The round's trace, at the speed that weapon throws it. Long guns that fire fast
                    // load a tracer every fourth round (to see where the burst goes), as they do.
                    const Character*  who   = sim_.GetCharacter(e.character);
                    const WeaponModel model = who ? who->EquippedModel() : WeaponModel::Pistol;
                    const float       speed = model == WeaponModel::Rifle ? 880.0f : model == WeaponModel::Marksman ? 820.0f : model == WeaponModel::Smg || model == WeaponModel::MachinePistol ? 400.0f
                                              : model == WeaponModel::Shotgun ? 390.0f : model == WeaponModel::HeavyPistol ? 420.0f : 360.0f;
                    const bool        belt  = model == WeaponModel::Rifle || model == WeaponModel::Smg || model == WeaponModel::MachinePistol;
                    if (e.character >= 0) {
                        if (shotsBy_.size() <= static_cast<size_t>(e.character)) shotsBy_.resize(static_cast<size_t>(e.character) + 1, 0);
                        lastShotTracer_ = belt && ++shotsBy_[static_cast<size_t>(e.character)] % 4 == 0;
                    } else {
                        lastShotTracer_ = false;
                    }
                    if (dev_.tracers && glm::distance(e.a, e.b) > 0.5f && model != WeaponModel::GrenadeLauncher && model != WeaponModel::PropGun) {
                        trail       = {e.a, e.b};
                        trailSpeed  = speed;
                        trailTracer = lastShotTracer_;
                        if (lastShotTracer_) render_.Fx().TracerSmoke(e.a, e.b);
                    }
                }
                break;
            case SimEvent::Pass:
                // On through what it struck: the trail bends where it came out (and goes on slower).
                if (!trail.empty()) {
                    if (glm::distance(trail.back(), e.a) > 1e-3f) trail.push_back(e.a);
                    trail.push_back(e.b);
                }
                break;
            case SimEvent::Impact: {
                if (dev_.showShots) dbg.DrawPersistentPoint(e.a, 0.05f, {1.0f, 1.0f, 1.0f}, 1.2f);
                const auto kind = static_cast<BodyKind>(static_cast<int>(e.value + 0.5f));
                // (world/Ballistics.h Matter: 1 glass, 2 wood, 3 steel, 4 soft. Glass shows no hole:
                // it breaks, or the pane is drawn clear over it. Where a round came out, the hole is
                // torn wider.)
                if (kind == BodyKind::World && e.matter != 1) render_.AddBulletHole(e.a, e.normal, 0.03f, e.side == 1 ? 0.06f : 0.045f);
                if (kind == BodyKind::Character || kind == BodyKind::RagdollBone) break;  // (blood: the Hit)
                const Particles::Surface surface = e.matter == 1                                                                         ? Particles::Surface::Glass
                                                   : e.matter == 2 || e.matter == 4                                                      ? Particles::Surface::Wood
                                                   : e.matter == 3                                                                       ? Particles::Surface::Metal
                                                   : kind == BodyKind::Vehicle || kind == BodyKind::VehiclePart || kind == BodyKind::Debris ? Particles::Surface::Metal
                                                   : kind == BodyKind::Prop                                                            ? Particles::Surface::Wood
                                                   : e.a.y < 0.05f                                                                     ? Particles::Surface::Earth
                                                                                                                                       : Particles::Surface::Concrete;
                render_.Fx().Impact(e.a, e.normal, lastShotDir_, surface);
                // Glancing off something hard: what is left of the round skips off it. (Under some
                // twenty degrees to the surface; a tracer goes on burning as it does.)
                if (dev_.tracers && (surface == Particles::Surface::Concrete || surface == Particles::Surface::Metal) && glm::dot(-lastShotDir_, e.normal) < 0.34f &&
                    glm::dot(-lastShotDir_, e.normal) > 0.0f) {
                    render_.Fx().Ricochet(e.a, e.normal, lastShotDir_, lastShotTracer_);
                }
                break;
            }
            case SimEvent::Hit:
                if (dev_.showShots) dbg.DrawPersistentSphere(e.a, 0.06f, {1.0f, 0.15f, 0.1f}, 0.5f, 8);
                hitMarker_ = 0.18f;
                render_.Fx().Blood(e.a, e.normal, e.value, glm::distance(e.a, e.b) > 1e-3f ? &e.b : nullptr);
                if (glm::distance(e.a, e.b) > 1e-3f) render_.AddBloodSpatter(sim_, e.b, e.normal);
                break;
            case SimEvent::Bounce: break;  // (heard, not seen: world/Sound.cpp)
            case SimEvent::Thump:
                if (dev_.showShots) dbg.DrawPersistentSphere(e.a, 0.12f, {1.0f, 0.5f, 0.1f}, 0.5f, 8);
                // A body or a thing landing hard raises a little dust.
                if (e.value > 120.0f || e.value == 0.0f) render_.Fx().Dust(e.a, glm::vec3(0.0f), e.value == 0.0f ? 0.3f : std::min(e.value / 400.0f, 1.5f));
                break;
            case SimEvent::Crash:
                if (e.character >= 0 && e.character < static_cast<int>(sim_.Cars().size())) render_.Fx().Crash(e.a, sim_.Cars()[static_cast<size_t>(e.character)]->vehicle.Velocity(), e.value);
                break;
            case SimEvent::Explosion:
                render_.AddScorch(e.a, e.value);
                render_.Fx().Explosion(e.a, e.value);
                break;
            default: break;
        }
    }
    lay();
}

// One row about the frame before this one: everything it measured is still in place now.
void GameLayer::TraceFrame() {
    const auto  now      = std::chrono::steady_clock::now();
    const float interval = traceFrame_.time_since_epoch().count() ? std::chrono::duration<float, std::milli>(now - traceFrame_).count() : 0.0f;
    traceFrame_          = now;
    const glm::vec2 mouse = traceMouse_;
    traceMouse_           = glm::vec2(se::InputManager::Get().GetMouseDelta());
    if (interval <= 0.0f) return;
    const auto      wall = std::chrono::system_clock::now();
    const std::time_t s  = std::chrono::system_clock::to_time_t(wall);
    std::tm         tm{};
    localtime_s(&tm, &s);
    const int        ms     = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(wall.time_since_epoch()).count() % 1000);
    const auto&      cam    = sim_.Camera();
    const glm::vec3  f      = cam.Forward();
    Character&       p      = sim_.Player();
    GLFWwindow*      window = static_cast<GLFWwindow*>(se::Application::Get().GetWindow().GetNativeWindow());
    int ragdolls = 0;
    for (auto& c : sim_.Characters()) ragdolls += c->GetRagdoll().Simulated() && !c->GetRagdoll().Asleep() ? 1 : 0;
    std::fprintf(trace_, "%02d:%02d:%02d.%03d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.2f,%.2f,%.2f,%d,%.2f,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.0f,", tm.tm_hour,
                 tm.tm_min, tm.tm_sec, ms, frames_, interval, traceUpdateMs_, state_.simMs, traceSubmitMs_, interval - traceUpdateMs_ - traceSubmitMs_, mouse.x, mouse.y,
                 glm::degrees(std::atan2(f.x, f.z)), glm::degrees(std::asin(glm::clamp(f.y, -1.0f, 1.0f))), glm::distance(cam.Position(), p.HeadWorld()),
                 mouseDown_[se::Mouse::ButtonRight] ? 1 : 0, glm::length(glm::vec2(p.Velocity().x, p.Velocity().z)), static_cast<int>(p.State()),
                 glfwGetWindowAttrib(window, GLFW_FOCUSED), state_.mouseCaptured ? 1 : 0, state_.showUI ? 1 : 0, traceRenderMs_[0], traceRenderMs_[1], traceRenderMs_[2],
                 traceRenderMs_[3], sim_.Times().physics, sim_.Times().npcs, ragdolls, p.ShotsFired());
    // Where the camera and the car it follows stood in that frame (on foot: the player, facing).
    const Car*      car  = sim_.PlayerCar();
    const glm::vec3 eye  = cam.Position(), body = car ? car->vehicle.Origin().pos : p.Position();
    const float     head = car ? YawOfQuat(car->vehicle.Origin().rot) : p.Yaw();
    std::fprintf(trace_, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f\n", eye.x, eye.y, eye.z, body.x, body.y, body.z, glm::degrees(head));
    if (frames_ % 120 == 0) std::fflush(trace_);
}

void GameLayer::OnUpdate(float ts) {
    se::Layer::OnUpdate(ts);
    if (!ready_ && !ContinueLoading()) return;
    if (devServer_) devServer_->DrainMainThread();
    if (trace_) TraceFrame();
    struct Took {
        std::chrono::steady_clock::time_point from = std::chrono::steady_clock::now();
        float&                                into;
        ~Took() { into = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - from).count(); }
    } took{.into = traceUpdateMs_};
    // Recording: every rendered frame is one simulation step, whatever it took to render and
    // encode, so the video plays at the right speed.
    if (!dev_.record.empty()) ts = 1.0f / 60.0f;
    // LOCO_FRAME_MS=<a-b>: each step as long as a frame of a to b ms, drawn from the frame's number,
    // whatever the frame took: uneven frames as the game gets them, replayed in a recording.
    {
        static const std::string frameMs = Env("LOCO_FRAME_MS");
        float                    lo = 0.0f, hi = 0.0f;
        if (!frameMs.empty() && std::sscanf(frameMs.c_str(), "%f-%f", &lo, &hi) == 2) {
            const float h = std::sin(static_cast<float>(frames_) * 12.9898f) * 43758.5453f;
            ts            = (lo + (hi - lo) * (h - std::floor(h))) * 0.001f;
        }
    }
    auto& input  = se::InputManager::Get();
    float realDt = std::min(ts, 1.0f / 20.0f);
    for (int key : kTrackedKeys) keyDown_[key] = input.IsKeyDown(static_cast<se::KeyCode>(key));
    // A key pressed by hand in a run that quits by itself (a check's picture): counted, and said
    // at the exit, so the check knows the run was not the one it scripted.
    if (dev_.quitAt > 0.0f)
        for (int key : kTrackedKeys) handKeys_ += keyDown_[key] && !keyPrev_[key];
    for (int b = 0; b < 3; ++b) mouseDown_[b] = input.IsMouseButtonDown(static_cast<se::MouseButton>(b));
    RunDevHooks(ts);

    // --- System keys ------------------------------------------------------------------------
    UpdateWeaponWheel(realDt);  // Tab: held, the weapon wheel; tapped, frees the mouse
    // A click in the picture takes the mouse back for the game, but not while the panels are up:
    // a panel dragged out of the window is a window of its own, and a click on it (or on a slider
    // the frame before it is known to be under the mouse) took the mouse away from the very panel
    // being worked in. With the panels up, only a tap of Tab gives the mouse back to the game.
    const bool overPanels = ImGui::GetCurrentContext() && (ImGui::GetIO().WantCaptureMouse || ImGui::IsAnyItemActive() || ImGui::IsWindowHovered(ImGuiHoveredFlags_AnyWindow));
    if (!state_.mouseCaptured && MousePressed(se::Mouse::ButtonLeft) && !overPanels && !state_.showUI && !dev_.demo && !bagFit_.Open()) {
        state_.mouseCaptured = true;
        input.SetCursorMode(se::CursorMode::Locked);
        mousePrev_[se::Mouse::ButtonLeft] = true;
    }
    if (Pressed(se::Key::F1)) state_.showUI = !state_.showUI;
    if (Pressed(se::Key::F2)) state_.draw.skeleton = !state_.draw.skeleton;
    // U, with the Ragdoll debug open: the NPC under the crosshair on its feet again where it lies.
    if (state_.draw.ragdollLimits && Pressed(se::Key::U)) {
        const int id = sim_.AimedCharacter();
        std::printf("ragdoll debug: %s\n", id > 0 && sim_.ReviveNpc(id) ? ("#" + std::to_string(id) + " on its feet again").c_str() : "no NPC under the crosshair");
    }
    // F9: the cluster geometry's debug view, in turn: triangles, clusters, groups, levels, off
    // (se::ClusterRenderer::View; SE_CLUSTER_VIEW=triangles... at the start).
    if (Pressed(se::Key::F9)) {
        int& view = se::ClusterRenderer::View();
        view      = (view + 1) % se::ClusterRenderer::kViewModes;
        std::printf("cluster view: %s\n", se::ClusterRenderer::ViewName(view));
    }
    // F8: the Bag fit editor (app/BagFitEditor.h): the mouse free, the player still, a free camera.
    // (LOCO_BAGFIT=1: opened once the level is up with the nearest bag on, for a check run.)
    static bool bagFitAtStart = Env("LOCO_BAGFIT") == "1";
    const bool  openBagFit    = bagFitAtStart && ready_ && !bagFit_.Open();
    if (openBagFit) bagFitAtStart = false;
    if ((Pressed(se::Key::F8) || openBagFit) && ready_ && !dev_.demo) {
        if (openBagFit && sim_.Player().WornBag() < 0) bagFit_.PutOnNearest(sim_);
        bagFit_.Toggle(sim_, camera_.GetPosition(), camera_.GetFront());
        state_.mouseCaptured = !bagFit_.Open();
        input.SetCursorMode(state_.mouseCaptured ? se::CursorMode::Locked : se::CursorMode::Normal);
    }
    if (bagFit_.Open()) {
        BagFitEditor::Input in;
        const glm::vec2     mp = glm::vec2(input.GetMousePosition());
        in.mouse               = mp;
        in.mouseDelta          = glm::vec2(input.GetMouseDelta());
        in.scroll              = input.GetScrollDelta();
        in.left                = mouseDown_[se::Mouse::ButtonLeft];
        in.right               = mouseDown_[se::Mouse::ButtonRight];
        in.middle              = mouseDown_[se::Mouse::ButtonMiddle];
        in.w = keyDown_[se::Key::W], in.a = keyDown_[se::Key::A], in.s = keyDown_[se::Key::S], in.d = keyDown_[se::Key::D];
        in.q = keyDown_[se::Key::Q], in.e = keyDown_[se::Key::E];
        in.wPressed = Pressed(se::Key::W), in.ePressed = Pressed(se::Key::E), in.fPressed = Pressed(se::Key::F);
        in.zPressed = Pressed(se::Key::Z), in.yPressed = Pressed(se::Key::Y), in.sPressed = Pressed(se::Key::S);
        in.shift = keyDown_[se::Key::LeftShift], in.ctrl = keyDown_[se::Key::LeftControl], in.alt = keyDown_[se::Key::LeftAlt];
        if (ImGui::GetCurrentContext()) {
            in.uiWantsMouse = ImGui::GetIO().WantCaptureMouse;
            in.uiWantsKeys  = ImGui::GetIO().WantTextInput;
        }
        bagFit_.Update(realDt, in, sim_);
    }
    // Motion matching is how the player moves when played (LOCO_MM=0: the blend instead); F7
    // switches between them, and the choice outlives a reset (F5). F6 shows it, LOCO_MM_DEBUG=1 from
    // the start. (Scripted runs set it themselves: the tour, segment by segment.)
    {
        static bool mmDrawFromEnv = Env("LOCO_MM_DEBUG") == "1";
        if (mmDrawFromEnv) state_.draw.motionMatch = true, mmDrawFromEnv = false;
        if (Pressed(se::Key::F6)) state_.draw.motionMatch = !state_.draw.motionMatch;
        if (Pressed(se::Key::F7)) playerMM_ = !playerMM_;
        if (!dev_.demo) sim_.Player().tuning.motionMatching = playerMM_;
    }
    if (Pressed(se::Key::H)) state_.showHelp = !state_.showHelp;
    const bool onPad = !dev_.demo && se::GamepadManager::Get().GetFirstConnectedId() >= 0;
    if (Pressed(se::Key::N) || (onPad && se::GamepadManager::Get().IsButtonPressed(se::Gamepad::Back))) render_.ToggleNightVision();
    if (Pressed(se::Key::L)) render_.ToggleFlashlight();
    if (bagFit_.Open() && Pressed(se::Key::P) && !ImGui::GetIO().WantTextInput) bagFit_.TogglePause();
    else if (Pressed(se::Key::P) || (onPad && se::GamepadManager::Get().IsButtonPressed(se::Gamepad::Start))) state_.paused = !state_.paused;
    if (Pressed(se::Key::F5)) state_.resetRequested = true;
    if (Pressed(se::Key::V)) fly_ = !fly_;
    if (Pressed(se::Key::M)) audio_.SetMuted(!audio_.Muted());
    // God mode: F3, or LOCO_GOD=1 from the start.
    {
        static bool fromEnv = Env("LOCO_GOD") == "1";
        if (fromEnv) sim_.Player().tuning.god = true, fromEnv = false;
        if (Pressed(se::Key::F3)) sim_.Player().tuning.god = !sim_.Player().tuning.god;
        // Endless rounds: F4, or LOCO_AMMO=1 from the start.
        static bool ammoFromEnv = Env("LOCO_AMMO") == "1";
        if (ammoFromEnv) sim_.Player().tuning.endlessAmmo = true, ammoFromEnv = false;
        if (Pressed(se::Key::F4)) sim_.Player().tuning.endlessAmmo = !sim_.Player().tuning.endlessAmmo;
    }
    if (state_.resetRequested) {
        state_.resetRequested = false;
        state_.previewClip    = nullptr;
        sim_.Reset();
        render_.Rebuild(sim_);
    }

    float dt = state_.paused || bagFit_.PausesBody() ? 0.0f : realDt * state_.timeScale;
    if (state_.stepOnce) {
        dt              = 1.0f / 60.0f;
        state_.stepOnce = false;
    }
    PlayerControls controls = !dev_.demo            ? ReadControls(realDt)
                              : dev_.demoKind == 5 ? WeaponGalleryControls(realDt)
                              : dev_.demoKind == 4 ? TourControls(static_cast<float>(realTime_))
                              : dev_.demoKind == 3 ? GalleryControls(realDt)
                              : dev_.demoKind == 2 ? ShowcaseControls(static_cast<float>(realTime_))
                                                   : DemoControls(static_cast<float>(realTime_));
    if (bagFit_.Open()) {
        // Fitting the bag: the player stands still (only what the editor asks of it).
        PlayerControls still;
        still.drop = bagFit_.TakeDrop();
        controls   = still;
    }

    // LOCO_REBAKE_AT=<s>: the light is baked again then, as the bake window's button does (draft: a
    // few seconds), for a run that checks it without anybody at the mouse.
    {
        static const float rebakeAt = ParseFloat(Env("LOCO_REBAKE_AT"), -1.0f);
        static bool        asked    = false;
        if (rebakeAt >= 0.0f && !asked && static_cast<float>(realTime_) >= rebakeAt) asked = true, render_.StartBake(sim_, 0);
    }
    // LOCO_WALK_AT=<s>: from then on the stick is held forward (a walk from where the level puts
    // the player, for pictures of it standing and then walking).
    {
        static const float walkAt = ParseFloat(Env("LOCO_WALK_AT"), -1.0f);
        if (walkAt >= 0.0f && static_cast<float>(realTime_) >= walkAt) controls.move = {0.0f, 1.0f}, controls.walk = true;
    }
    // LOCO_SPIN=<deg/s>: two seconds still, two swinging the camera fast, and so on, so that both
    // are measured under the same load from the rest of the machine. LOCO_SPIN_AIM=1: while
    // aiming and walking.
    {
        static const float spin = ParseFloat(Env("LOCO_SPIN"), 0.0f);
        static const bool  aim  = Env("LOCO_SPIN_AIM") == "1";
        if (spin != 0.0f) {
            const float t = static_cast<float>(realTime_);
            if (frames_ > 60) phaseTimes_[spinning_ ? 1 : 0].push_back(ts * 1000.0f);  // the frame just shown
            spinning_ = std::fmod(t, 4.0f) >= 2.0f;
            if (spinning_) {
                controls.lookYaw += Radians(spin) * realDt * (std::fmod(t, 1.0f) < 0.5f ? 1.0f : -1.0f);
                controls.lookPitch += Radians(spin * 0.15f) * realDt * std::sin(t * 5.0f);
            }
            if (aim) controls.aim = true, controls.move = {0.0f, std::fmod(t, 2.0f) < 1.0f ? 1.0f : -1.0f};
        }
    }

    controls.faceView = render_.FlashlightOn();
    // LOCO_TURN=<deg/s>: the camera turned round at that rate, nodding slowly up and down (a look
    // round a room, for a recording).
    {
        static const float turn = ParseFloat(Env("LOCO_TURN"), 0.0f);
        if (turn != 0.0f) {
            controls.lookYaw += Radians(turn) * realDt;
            controls.lookPitch += Radians(8.0f) * realDt * std::cos(static_cast<float>(realTime_) * 0.9f);
        }
    }

    // LOCO_PREVIEW=<slot>: play that clip alone on the player (what the converted clip itself
    // looks like, before the blend and the procedural layers), for unattended captures.
    {
        static const std::string previewSlot = Env("LOCO_PREVIEW");
        if (!previewSlot.empty() && !state_.previewClip) {
            state_.previewClip    = sim_.Anims().Get(previewSlot);
            state_.previewPlaying = true;
            state_.previewTime    = 0.0f;
            if (dev_.camera.empty()) dev_.camera = "front34";
        }
    }
    // Clip preview: the Animation Set panel plays any slot on the player.
    if (state_.previewClip) {
        if (state_.previewPlaying) state_.previewTime += dt;
        if (state_.previewClip->duration > 0.0f && state_.previewTime > state_.previewClip->duration) {
            state_.previewTime = state_.previewClip->loop ? std::fmod(state_.previewTime, state_.previewClip->duration) : state_.previewClip->duration;
        }
        sim_.Player().SetPreview(state_.previewClip, state_.previewTime);
    } else {
        sim_.Player().SetPreview(nullptr, 0.0f);
    }

    // Flying (V): the player is carried where the camera looks (W/S), sideways (A/D), up (Space) and
    // down (Ctrl), faster with Shift, through whatever is there. Let go of in the air, it falls.
    if (fly_ && dt > 0.0f) {
        Character& p = sim_.Player();
        if (p.Alive() && !p.InVehicle() && p.State() != BodyState::Ragdoll) {
            const glm::vec3 fwd   = sim_.Camera().Forward();
            const glm::vec3 right = SafeNormalize(glm::cross(fwd, kUp), glm::vec3(-1.0f, 0.0f, 0.0f));
            glm::vec3       go    = fwd * controls.move.y + right * controls.move.x + kUp * ((keyDown_[se::Key::Space] ? 1.0f : 0.0f) - (keyDown_[se::Key::LeftControl] ? 1.0f : 0.0f));
            if (glm::length(go) > 1.0f) go = glm::normalize(go);
            p.Teleport(p.Position() + go * ((keyDown_[se::Key::LeftShift] ? 32.0f : 11.0f) * dt), YawOf(sim_.Camera().FlatForward()));
            controls.move = {0.0f, 0.0f};
            controls.jump = controls.sprint = controls.vehicle = false;
        }
    }
    auto t0 = std::chrono::steady_clock::now();
    if (dt <= 0.0f && bagFit_.Open() && ready_) sim_.Player().RefreshWornBag();  // the body stopped: the bag still follows the fitting
    if (dt > 0.0f) {
        sim_.Step(controls, dt);
        // A pad to another level: the game starts again there, and this one closes. (Not on a
        // run made by a script: that one is about the level it was started in.)
        // (LOCO_ALLOW_RELAUNCH=1: on such a run too, to check the pad itself.)
        const bool scripted = dev_.demo || !dev_.captureDir.empty() || !dev_.record.empty() || dev_.quitAt > 0.0f;
        if (!leaving_ && !sim_.LevelAsked().empty() && (!scripted || Env("LOCO_ALLOW_RELAUNCH") == "1")) {
            leaving_ = true;
            if (RelaunchInLevel(sim_.LevelAsked().substr(6))) se::Application::Get().Close();
        }
        HandleEvents();
        render_.UpdateFx(sim_, dt);
        // What there is to hear of that step, from where the camera is.
        heard_.clear(), engines_.clear();
        soundDirector_.Step(sim_, camera_.GetPosition(), dt, heard_, &engines_);
        if (audio_.Ready()) {
            audio_.SetListener(camera_.GetPosition(), sim_.Camera().Forward());
            audio_.SetRoom(soundDirector_.Room());
            audio_.SetUnderwater(std::max(sim_.WaterDepth(camera_.GetPosition()), 0.0f));
            audio_.Play(heard_);
            audio_.Engines(engines_);
            audio_.Update(dt);
        }
    }
    state_.simMs   = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    state_.frameMs = ts * 1000.0f;
    if (frames_ > 30) simTimes_.push_back(state_.simMs);
    hitMarker_     = std::max(0.0f, hitMarker_ - realDt);

    IslandsPerf(ts);

    // --- Camera -----------------------------------------------------------------------------
    const auto& cam = sim_.Camera();
    glm::vec3   f   = cam.Forward();
    glm::vec3   eye = cam.Position();
    float       fov = cam.Fov();
    if (!dev_.camera.empty()) {
        // Inspection camera pinned around the player.
        Character& pl    = sim_.Player();
        glm::vec3  chest = pl.Position() + kUp * 1.05f;
        if (pl.State() == BodyState::Ragdoll || pl.State() == BodyState::Dead) chest = pl.GetRagdoll().PartPose(Ragdoll::Torso).pos;
        glm::vec3 fwd = pl.Forward(), right = glm::cross(fwd, kUp);
        eye = chest + right * 3.0f + kUp * 0.2f;
        if (dev_.camera == "front") eye = chest + fwd * 3.2f + kUp * 0.2f;
        if (dev_.camera == "left") eye = chest - right * 3.0f + kUp * 0.2f;
        if (dev_.camera == "front34") eye = chest + fwd * 2.4f + right * 1.8f + kUp * 0.3f;
        if (dev_.camera == "near") eye = chest + fwd * 0.75f + right * 1.15f + kUp * 0.1f;
        // "high": from 12 m up and 16 m behind (what lies round the player: the sound cloud).
        if (dev_.camera == "high") eye = chest - fwd * 16.0f + kUp * 12.0f;
        // "back34": from behind the right shoulder (what is carried on the back, and the arm that reaches for it).
        if (dev_.camera == "back34") eye = chest - fwd * 1.5f + right * 1.0f + kUp * 0.35f;
        glm::vec3 target = dev_.camera == "near" ? chest + fwd * 0.15f - kUp * 0.12f : chest;
        // "grip": close on the weapon hand from its own side; "gripl" from the other side.
        if (dev_.camera == "grip" || dev_.camera == "gripl") {
            target = pl.PalmWorld(kRight) + fwd * 0.08f;
            eye    = target + right * (dev_.camera == "grip" ? 0.75f : -0.75f) + fwd * 0.12f + kUp * 0.06f;
        }
        // closer on each hand: "handr" from the right and below, "handf" from ahead of it, "handl"
        // the support hand from its own side and below
        if (dev_.camera == "handr" || dev_.camera == "handf" || dev_.camera == "handl") {
            target = pl.PalmWorld(dev_.camera == "handl" ? kLeft : kRight);
            eye    = target + (dev_.camera == "handr"   ? right * 0.42f - kUp * 0.08f
                               : dev_.camera == "handf" ? right * 0.22f + fwd * 0.36f - kUp * 0.05f
                                                        : right * -0.40f + fwd * 0.10f - kUp * 0.12f);
        }
        if (dev_.camera == "profile") eye = chest + right * 1.6f + fwd * 0.2f, target = chest + fwd * 0.2f;
        // "look:ex,ey,ez,tx,ty,tz": a fixed camera anywhere in the level, looking at a point.
        // "car:side,up,back": around the car the player is in, in the car's own axes.
        float v[6];
        if (std::sscanf(dev_.camera.c_str(), "look:%f,%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
            eye    = {v[0], v[1], v[2]};
            target = {v[3], v[4], v[5]};
        } else if (float o[8]; std::sscanf(dev_.camera.c_str(), "orbit:%f,%f,%f,%f,%f,%f,%f,%f", &o[0], &o[1], &o[2], &o[3], &o[4], &o[5], &o[6], &o[7]) == 8) {
            // "orbit:cx,cy,cz,radius,height,degPerSec,startDeg,sway": round a point, looking at it,
            // the eye rising and falling by `sway` metres as it goes. A camera that moves over a
            // level that does not: what a frame drawn so shows that the same view drawn standing
            // still does not is an error of something that leans on the last frame.
            const float a = Radians(o[6] + o[5] * static_cast<float>(realTime_));
            target        = {o[0], o[1], o[2]};
            eye           = target + glm::vec3(std::cos(a) * o[3], o[4] + o[7] * std::sin(a * 2.3f), std::sin(a) * o[3]);
        } else if (std::sscanf(dev_.camera.c_str(), "car:%f,%f,%f", &v[0], &v[1], &v[2]) == 3) {
            if (Car* car = sim_.PlayerCar()) {
                target = car->vehicle.ToWorld({0.0f, 0.7f, 0.0f});
                eye    = car->vehicle.ToWorld({v[0], v[1], -v[2]});
            }
        }
        f   = glm::normalize(target - eye);
        fov = 50.0f;
    }
    if (bagFit_.CameraActive()) {
        eye = bagFit_.Eye();
        f   = bagFit_.Forward();
        fov = 50.0f;
    }
    lastEye_ = eye, lastLook_ = eye + f * 4.0f;
    camera_.SetPosition(eye);
    camera_.SetYaw(Degrees(std::atan2(f.z, f.x)));
    camera_.SetPitch(Degrees(std::asin(std::clamp(f.y, -1.0f, 1.0f))));
    camera_.SetZoom(fov);
    // Nothing is cut off by distance: the far plane is 100 km away, further than anything stands.
    // (It was 100 m, the engine's default: the proving ground ended in mid-air half way along.
    // How finely depth is told apart depends on the near plane, hardly at all on the far one.)
    camera_.SetClip(sim_.GetLevel().finished ? 0.15f : 0.1f, 100000.0f);

    se::DebugRenderer::Get().Update(realDt);
    scene_->OnUpdate(dt);
    render_.SetEye(camera_.GetPosition());
    render_.Sync(sim_);
    // The sound cloud (the Sound field panel): the baked acoustics drawn over the level, given to
    // the renderer with the rest of the particles.
    soundCloud_.Update(soundField_, sim_, sim_.Player().Position() + glm::vec3(0.0f, 1.6f, 0.0f), camera_.GetPosition());
    if (soundCloud_.GetStats().puffs > 0) {
        std::vector<se::SceneRenderer::ParticleData> all = render_.DrawnParticles();
        soundCloud_.Fill(all);
        se::Application::Get().GetRenderer().GetSceneRenderer().SetParticles(std::move(all));
    }
    ui_->PushFrame(sim_, state_);

    for (int key : kTrackedKeys) keyPrev_[key] = keyDown_[key];
    for (int b = 0; b < 3; ++b) mousePrev_[b] = mouseDown_[b];
}

// ------------------------------------------------------------------------------------------
void GameLayer::DrawDebug() {
    // (Worked out in the next tick's animation, and only while it is drawn: it samples the blend.)
    for (size_t ci = 0; ci < sim_.Characters().size(); ++ci) {
        sim_.Characters()[ci]->SetPlanFeet(dev_.hud && state_.draw.footPlan && (ci == 0 || state_.draw.npcs));
        sim_.Characters()[ci]->SetMatchDebug(dev_.hud && state_.draw.motionMatch && (ci == 0 || state_.draw.npcs));
    }
    if (!dev_.hud) return;
    auto&       dbg = se::DebugRenderer::Get();
    const auto& d   = state_.draw;
    // (Not under the weapon wheel: the 3D text is drawn over the HUD.)
    static const bool wheelShown = !Env("LOCO_SHOW_WHEEL").empty();
    if (d.labels && !wheel_.open && !wheelShown) {
        glm::vec3 eye = sim_.Camera().Position();
        for (const auto& l : sim_.GetLevel().labels) {
            if (glm::distance(l.pos, eye) < 45.0f) dbg.DrawText3D(l.pos, l.text, {1.0f, 0.92f, 0.6f}, 1.0f);
        }
    }
    size_t count = d.npcs ? sim_.Characters().size() : 1;
    for (size_t ci = 0; ci < count; ++ci) {
        Character&  c  = *sim_.Characters()[ci];
        const auto& sk = c.Skel();
        const auto& db = c.Debug();
        Xform       W  = c.World();
        if (d.skeleton) {
            for (int b = 0; b < sk.Count(); ++b) {
                int p = sk[b].parent;
                if (p >= 0) dbg.DrawLine(W.Apply(c.Globals()[p].pos), W.Apply(c.Globals()[b].pos), {0.2f, 1.0f, 0.9f});
            }
        }
        if (d.feet && c.State() != BodyState::Ragdoll && c.State() != BodyState::Dead) {
            for (int s = 0; s < 2; ++s) {
                // Green: planted and locked. Yellow: in contact. Grey: swinging.
                glm::vec3 col = db.locked[s] ? glm::vec3(0.2f, 1.0f, 0.3f) : db.contact[s] > 0.5f ? glm::vec3(1.0f, 0.9f, 0.2f) : glm::vec3(0.55f);
                dbg.DrawCircle(db.footTarget[s] - kUp * sk.AnkleHeight(static_cast<Side>(s)) + kUp * 0.01f, 0.09f, col);
                if (db.locked[s]) dbg.DrawPoint(db.footLockPos[s], 0.03f, {0.2f, 1.0f, 0.3f});
            }
        }
        if (d.footPlan && c.State() != BodyState::Ragdoll && c.State() != BodyState::Dead && !c.InVehicle()) {
            // Where the feet will be put down. The clips decide it (a foot lands where the walk,
            // jog or run being played puts it, at the speed it is played at); the foot IK holds a
            // planted foot there, and steps it again once the body has gone past what it allows:
            //   green ring  around a planted foot: the animated foot may get this far from it
            //               (tuning.footLockMaxDist) before it is picked up and put down again;
            //   orange ring under each hip: a planted foot further out than this (80 % of the
            //               leg, flat) is stepped again too;
            //   magenta     the next plant of a swinging foot, with the seconds to it.
            const float ground = c.Position().y;
            for (int s = 0; s < 2; ++s) {
                const Side side = static_cast<Side>(s);
                const char* name = s == 0 ? "L" : "R";
                if (db.locked[s]) dbg.DrawCircle(Flatten(db.footLockPos[s]) + kUp * (db.footLockPos[s].y - sk.AnkleHeight(side) + 0.015f), c.tuning.footLockMaxDist, {0.25f, 0.8f, 0.35f});
                const glm::vec3 hip = {db.hipWorld[s].x, ground + 0.02f, db.hipWorld[s].z};
                dbg.DrawCircle(hip, sk.LegLength(side) * 0.80f, {0.95f, 0.55f, 0.15f});
                if (db.footPlanIn[s] < 0.0f) continue;
                glm::vec3 at = db.footPlan[s];
                RayHit    hit;
                if (sim_.Physics().Raycast(at + kUp * 0.6f, at - kUp * 1.2f, hit, loco::Layer::Static) && hit.normal.y > 0.5f) at.y = hit.point.y;
                else at.y -= sk.AnkleHeight(side);
                const glm::vec3 col = {1.0f, 0.25f, 0.85f};
                dbg.DrawCircle(at + kUp * 0.012f, 0.07f, col);
                dbg.DrawLine(at + glm::vec3(-0.06f, 0.012f, 0.0f), at + glm::vec3(0.06f, 0.012f, 0.0f), col);
                dbg.DrawLine(at + glm::vec3(0.0f, 0.012f, -0.06f), at + glm::vec3(0.0f, 0.012f, 0.06f), col);
                dbg.DrawLine(db.footTarget[s] - kUp * sk.AnkleHeight(side), at + kUp * 0.012f, col * 0.6f);
                char text[48];
                std::snprintf(text, sizeof(text), "%s %.2fs", name, db.footPlanIn[s]);
                dbg.DrawText3D(at + kUp * 0.08f, text, col, 0.7f);
            }
            char text[96];
            std::snprintf(text, sizeof(text), "stride %.2f m  rate %.2f  resteps %d", db.footPlanStride, db.playRate, db.resteps);
            dbg.DrawText3D(c.Position() + kUp * 2.05f, text, {1.0f, 0.6f, 0.9f}, 0.8f);
        }
        if (d.motionMatch && db.match.on) {
            // Motion matching:
            //   cyan    what was asked: the capsule's own path over the next second (thin) and the
            //           three points the search compares, with the way the body will face there;
            //   orange  what plays: the matched frame's root over the same second, and its facing;
            //   balls   the feet as that frame has them (green: still, a planted foot; yellow:
            //           swinging), with their speed over the ground (a tenth of a second's way).
            const auto&     mm   = db.match;
            const glm::vec3 lift = kUp * 0.04f, ask = {0.2f, 0.85f, 1.0f}, play = {1.0f, 0.55f, 0.1f};
            glm::vec3       prev = c.Position();
            for (const glm::vec3& p : mm.path) {
                dbg.DrawLine(prev + lift, p + lift, ask * 0.6f);
                prev = p;
            }
            prev = c.Position();
            for (int k = 0; k < MotionDatabase::kTraj; ++k) {
                dbg.DrawCircle(mm.query[k] + lift, 0.09f, ask);
                dbg.DrawArrow(mm.query[k] + lift, mm.query[k] + lift + mm.queryDir[k] * 0.4f, ask, 0.08f);
                dbg.DrawLine(prev + lift * 2.0f, mm.playing[k] + lift * 2.0f, play);
                dbg.DrawCircle(mm.playing[k] + lift * 2.0f, 0.065f, play);
                dbg.DrawArrow(mm.playing[k] + lift * 2.0f, mm.playing[k] + lift * 2.0f + mm.playingDir[k] * 0.3f, play, 0.06f);
                prev = mm.playing[k];
            }
            for (int s = 0; s < 2; ++s) {
                const bool      still = glm::length(mm.footVel[s]) < 0.4f;
                const glm::vec3 col   = still ? glm::vec3(0.25f, 1.0f, 0.35f) : glm::vec3(1.0f, 0.9f, 0.2f);
                dbg.DrawSphere(mm.feet[s], 0.035f, col, 6);
                if (!still) dbg.DrawArrow(mm.feet[s], mm.feet[s] + mm.footVel[s] * 0.1f, col, 0.04f);
            }
            char text[200];
            std::snprintf(text, sizeof(text), "%s  %.2f s  x%.2f  curve %+.0f deg/s (asked %+.0f)", mm.clip.c_str(), mm.time, mm.rate, Degrees(mm.bend), Degrees(mm.turnRate));
            dbg.DrawText3D(c.Position() + kUp * 2.32f, text, play, 0.8f);
            std::snprintf(text, sizeof(text), "cost %.2f: traj %.2f facing %.2f feet %.2f foot vel %.2f hips %.2f", mm.cost, mm.group[0], mm.group[1], mm.group[2], mm.group[3], mm.group[4]);
            dbg.DrawText3D(c.Position() + kUp * 2.2f, text, {0.9f, 0.9f, 0.9f}, 0.7f);
            if (!mm.history.empty()) {
                const auto& h = mm.history.back();
                std::snprintf(text, sizeof(text), "switches %d, last %.1f s ago%s", db.switches, mm.sinceSwitch, h.forced ? " (forced)" : "");
                dbg.DrawText3D(c.Position() + kUp * 2.09f, text, ask, 0.7f);
            }
        }
        if (d.capsule) {
            const auto& m   = c.Mover();
            float       h   = m.CurrentHeight() - m.Config().stepHeight;
            float       seg = std::max(h - 2.0f * m.Config().radius, 0.02f);
            DrawCapsuleLines({m.Feet() + kUp * (m.Config().stepHeight + h * 0.5f), kQuatIdentity}, m.Config().radius, seg, {0.9f, 0.9f, 0.2f});
            // Crouched: the knees' capsule ahead.
            if (glm::length(m.Ahead()) > 1e-3f) DrawCapsuleLines({m.Feet() + m.Ahead() + kUp * (m.Config().stepHeight + h * 0.5f), kQuatIdentity}, m.KneesRadius(), seg, {0.9f, 0.75f, 0.2f});
            dbg.DrawCircle(m.Feet() + kUp * 0.01f, m.Config().radius * 0.75f, {0.9f, 0.6f, 0.2f});
        }
        if (d.velocity) {
            glm::vec3 base = c.Position() + kUp * 0.05f;
            dbg.DrawArrow(base, base + Flatten(c.Velocity()) * 0.4f, {0.2f, 0.6f, 1.0f}, 0.12f);
            dbg.DrawArrow(base, base + db.desiredVelocity * 0.4f, {1.0f, 0.4f, 0.8f}, 0.10f);
            dbg.DrawArrow(base + kUp * 0.02f, base + kUp * 0.02f + c.Forward() * 0.6f, {1.0f, 1.0f, 1.0f}, 0.08f);
        }
        if (d.aim && c.Equipped() != WeaponKind::None && c.Aiming()) {
            dbg.DrawLine(db.muzzleWorld, db.muzzleWorld + db.muzzleDirWorld * 4.0f, {1.0f, 0.2f, 0.2f});
            if (ci == 0) dbg.DrawSphere(sim_.AimPoint(), 0.04f, {1.0f, 0.2f, 0.2f}, 6);
        }
        if (d.ragdoll) {
            auto& phys = sim_.Physics();
            for (const auto& part : c.GetRagdoll().Parts()) {
                Xform     x   = phys.GetPose(part.body);
                glm::vec3 col = c.GetRagdoll().Simulated() ? glm::vec3(1.0f, 0.5f, 0.1f) : glm::vec3(0.4f, 0.8f, 1.0f);
                if (part.shape.type == ShapeDesc::Box) DrawBoxLines(x, part.shape.half, col);
                else if (part.shape.type == ShapeDesc::Capsule) DrawCapsuleLines(x, part.shape.radius, part.shape.height, col);
                else dbg.DrawSphere(x.pos, part.shape.radius, col, 10);
            }
        }
    }
    // Ragdoll debug: each joint of every body off its animation, at its pivot: green inside its
    // limits, yellow within 5 deg, red past them, with how far.
    if (d.ragdollLimits) {
        const glm::vec3 eye = sim_.Camera().Position();
        for (const auto& who : sim_.Characters()) {
            const Ragdoll& rd = who->GetRagdoll();
            if (!rd.Built() || !rd.Simulated() || glm::distance(rd.PartPose(Ragdoll::Pelvis).pos, eye) > 40.0f) continue;
            for (int p = 1; p < Ragdoll::PartCount; ++p) {
                const JointState j     = rd.Joint(p);
                const glm::vec3  pivot = rd.JointPivot(p);
                const bool       past  = j.overLimit > Radians(2.0f);
                const glm::vec3  col   = past ? glm::vec3(1.0f, 0.2f, 0.15f) : std::min(j.swingLeft, j.twistLeft) < Radians(5.0f) ? glm::vec3(1.0f, 0.85f, 0.2f) : glm::vec3(0.3f, 0.9f, 0.35f);
                dbg.DrawSphere(pivot, past ? 0.035f : 0.022f, col, 6);
                if (past) {
                    char text[48];
                    std::snprintf(text, sizeof(text), "%s +%.0f", RagdollJointName(p), Degrees(j.overLimit));
                    dbg.DrawText3D(pivot + kUp * 0.06f, text, col, 0.8f);
                }
            }
        }
    }
    if (d.camera) dbg.DrawSphere(sim_.Camera().Pivot(), 0.05f, {1.0f, 1.0f, 0.2f}, 6);
}

// The HUD's pictograms (the test gun's loads, the weapons in the wheel): grey faces lit from above
// and the left, a black border all round. The border is the shape drawn in black a few times
// round a small circle under the faces, so it is as thick everywhere and round at the corners
// (a thick line drawn along a sharp corner sticks out past it); the faces are each moved in a
// little on top, which leaves a thinner black line where two of them meet.
namespace {

struct IconInk {
    ImU32 ink, paper, lit, shade;
};
IconInk Inks(int alpha) {
    const ImU32 a = static_cast<ImU32>(std::clamp(alpha, 0, 255)) << IM_COL32_A_SHIFT;
    return {a | IM_COL32(0, 0, 0, 0), a | IM_COL32(196, 196, 196, 0), a | IM_COL32(236, 236, 236, 0), a | IM_COL32(128, 128, 128, 0)};
}

// Clockwise on the screen (y down), which is what ImGui fills smoothly.
void Clockwise(std::vector<ImVec2>& v) {
    float area = 0.0f;
    for (size_t i = 0; i < v.size(); ++i) area += v[i].x * v[(i + 1) % v.size()].y - v[(i + 1) % v.size()].x * v[i].y;
    if (area < 0.0f) std::reverse(v.begin(), v.end());
}

// A convex outline, clockwise, with every side moved in by d (out, for d < 0).
std::vector<ImVec2> Inset(const std::vector<ImVec2>& v, float d) {
    const size_t        n = v.size();
    std::vector<ImVec2> out(n);
    auto normal = [&](size_t i) {  // out of the side from v[i] to v[i + 1]
        const ImVec2 a = v[i], b = v[(i + 1) % n];
        const float  dx = b.x - a.x, dy = b.y - a.y, l = std::max(std::sqrt(dx * dx + dy * dy), 1e-6f);
        return ImVec2(dy / l, -dx / l);
    };
    for (size_t i = 0; i < n; ++i) {
        const ImVec2 n1 = normal((i + n - 1) % n), n2 = normal(i);
        const float  k  = d / std::max(1.0f + n1.x * n2.x + n1.y * n2.y, 0.2f);
        out[i]          = ImVec2(v[i].x - (n1.x + n2.x) * k, v[i].y - (n1.y + n2.y) * k);
    }
    return out;
}

std::vector<ImVec2> Shifted(const std::vector<ImVec2>& v, ImVec2 by) {
    std::vector<ImVec2> out(v);
    for (ImVec2& p : out) p.x += by.x, p.y += by.y;
    return out;
}

// The black under a set of outlines: each drawn twelve times round a circle of `edge` pixels.
void Border(ImDrawList* dl, const std::vector<std::vector<ImVec2>>& outlines, float edge, ImU32 ink, bool convex) {
    for (int i = 0; i < 12; ++i) {
        const float  a = kTwoPi * static_cast<float>(i) / 12.0f;
        const ImVec2 by(std::cos(a) * edge, std::sin(a) * edge);
        for (const auto& o : outlines) {
            const auto s = Shifted(o, by);
            if (convex) dl->AddConvexPolyFilled(s.data(), static_cast<int>(s.size()), ink);
            else dl->AddConcavePolyFilled(s.data(), static_cast<int>(s.size()), ink);
        }
    }
}

void Fill(ImDrawList* dl, const std::vector<ImVec2>& v, ImU32 col) { dl->AddConvexPolyFilled(v.data(), static_cast<int>(v.size()), col); }

}  // namespace

// Text with a black border round it (the HUD's numbers and names, straight on the picture).
static void OutlinedText(ImDrawList* dl, ImVec2 at, float size, ImU32 col, const char* text, int alpha = 255) {
    const ImU32 ink = static_cast<ImU32>(std::clamp(alpha, 0, 255)) << IM_COL32_A_SHIFT;
    const float e   = std::max(1.5f, size * 0.06f);
    for (int i = 0; i < 8; ++i) {
        const float a = kTwoPi * static_cast<float>(i) / 8.0f;
        dl->AddText(ImGui::GetFont(), size, ImVec2(at.x + std::cos(a) * e, at.y + std::sin(a) * e), ink, text);
    }
    dl->AddText(ImGui::GetFont(), size, at, col, text);
}

// A load of the test gun (PropLibrary::GunLoads order), `size` pixels across.
static void DrawLoadIcon(ImDrawList* dl, ImVec2 c, float size, int load, int alpha = 255) {
    const float   s = size * 0.5f, edge = std::max(1.5f, size * 0.045f), seam = std::max(1.0f, size * 0.03f);
    const IconInk k = Inks(alpha);
    auto P = [&](float x, float y) { return ImVec2(c.x + x * s, c.y + y * s); };
    // (Angles grow clockwise on the screen. Closed: the last point is not the first again.)
    auto arc = [&](float cx, float cy, float rx, float ry, float a0, float a1, bool closed) {
        std::vector<ImVec2> v;
        const int           n = 28;
        for (int i = 0; i <= n - (closed ? 1 : 0); ++i) {
            const float a = a0 + (a1 - a0) * static_cast<float>(i) / static_cast<float>(n);
            v.push_back(P(cx + rx * std::cos(a), cy + ry * std::sin(a)));
        }
        return v;
    };
    auto line = [&](float x0, float y0, float x1, float y1, float w) { dl->AddLine(P(x0, y0), P(x1, y1), k.ink, w); };
    // A box seen from the front, a little from above and from the right; half sizes. Its front
    // face (x0, y0 top left; x1, y1 bottom right) and how far back the top goes.
    struct Box {
        float x0, y0, x1, y1, dx, dy;
    };
    auto box = [&](float w, float h, float d) {
        Box b{0.0f, 0.0f, 0.0f, 0.0f, d * 0.8f, d * 0.6f};
        b.x0 = -(2.0f * w + b.dx) * 0.5f, b.x1 = b.x0 + 2.0f * w;
        b.y1 = (2.0f * h + b.dy) * 0.5f, b.y0 = b.y1 - 2.0f * h;
        const std::vector<ImVec2> top{P(b.x0, b.y0), P(b.x0 + b.dx, b.y0 - b.dy), P(b.x1 + b.dx, b.y0 - b.dy), P(b.x1, b.y0)};
        const std::vector<ImVec2> side{P(b.x1, b.y0), P(b.x1 + b.dx, b.y0 - b.dy), P(b.x1 + b.dx, b.y1 - b.dy), P(b.x1, b.y1)};
        const std::vector<ImVec2> front{P(b.x0, b.y0), P(b.x1, b.y0), P(b.x1, b.y1), P(b.x0, b.y1)};
        const std::vector<ImVec2> all{P(b.x0, b.y0), P(b.x0 + b.dx, b.y0 - b.dy), P(b.x1 + b.dx, b.y0 - b.dy), P(b.x1 + b.dx, b.y1 - b.dy), P(b.x1, b.y1), P(b.x0, b.y1)};
        Border(dl, {all}, edge, k.ink, true);
        Fill(dl, all, k.ink);
        Fill(dl, Inset(top, seam * 0.5f), k.lit);
        Fill(dl, Inset(side, seam * 0.5f), k.shade);
        Fill(dl, Inset(front, seam * 0.5f), k.paper);
        return b;
    };
    switch (load) {
        case 0: {  // ball: its seams
            for (int i = 0; i < 12; ++i) {
                const float a = kTwoPi * static_cast<float>(i) / 12.0f;
                dl->AddCircleFilled(ImVec2(c.x + std::cos(a) * edge, c.y + std::sin(a) * edge), 0.8f * s, k.ink, 40);
            }
            dl->AddCircleFilled(c, 0.8f * s, k.shade, 40);
            dl->AddCircleFilled(P(-0.08f, -0.08f), 0.7f * s, k.paper, 40);
            dl->AddCircleFilled(P(-0.3f, -0.3f), 0.22f * s, k.lit, 24);
            line(-0.8f, 0.0f, 0.8f, 0.0f, seam);
            line(0.0f, -0.8f, 0.0f, 0.8f, seam);
            const auto l = arc(-1.3f, 0.0f, 1.0f, 1.0f, -0.66f, 0.66f, false), r = arc(1.3f, 0.0f, 1.0f, 1.0f, kPi - 0.66f, kPi + 0.66f, false);
            dl->AddPolyline(l.data(), static_cast<int>(l.size()), k.ink, ImDrawFlags_None, seam);
            dl->AddPolyline(r.data(), static_cast<int>(r.size()), k.ink, ImDrawFlags_None, seam);
            break;
        }
        case 1: {  // brick: long and flat, two holes on top
            const Box   b  = box(0.86f, 0.28f, 0.5f);
            const float cx = 0.5f * (b.x0 + b.x1) + 0.5f * b.dx, cy = b.y0 - 0.5f * b.dy;
            for (float off : {-0.42f, 0.42f}) Fill(dl, arc(cx + off, cy, 0.15f, 0.08f, 0.0f, kTwoPi, true), k.ink);
            break;
        }
        case 2: {  // small box: cardboard, taped shut (the tape a black band along the faces)
            const Box   b  = box(0.44f, 0.4f, 0.44f);
            const float mx = 0.5f * (b.x0 + b.x1), w = 0.06f;
            Fill(dl, {P(mx - w, b.y0), P(mx - w + b.dx, b.y0 - b.dy), P(mx + w + b.dx, b.y0 - b.dy), P(mx + w, b.y0)}, k.ink);
            Fill(dl, {P(mx - w, b.y0), P(mx + w, b.y0), P(mx + w, b.y0 + 0.4f * (b.y1 - b.y0)), P(mx - w, b.y0 + 0.4f * (b.y1 - b.y0))}, k.ink);
            break;
        }
        case 3: {  // crate: a framed front with a brace, a plank seam on top
            const Box   b  = box(0.6f, 0.56f, 0.5f);
            const float e  = 0.14f;
            const std::vector<ImVec2> frame{P(b.x0 + e, b.y0 + e), P(b.x1 - e, b.y0 + e), P(b.x1 - e, b.y1 - e), P(b.x0 + e, b.y1 - e)};
            Fill(dl, frame, k.ink);
            Fill(dl, Inset(frame, seam), k.paper);
            // The brace, its ends cut along the frame's sides.
            const ImVec2 lo = Inset(frame, seam)[3], hi = Inset(frame, seam)[1];
            const float  h  = 2.2f * seam;
            Fill(dl, {ImVec2(lo.x, lo.y - h), hi, ImVec2(hi.x, hi.y + h), lo}, k.ink);
            const float my = b.y0 - 0.5f * b.dy;
            dl->AddLine(P(b.x0 + 0.5f * b.dx, my), P(b.x1 + 0.5f * b.dx, my), k.ink, seam);
            break;
        }
        case 4: {  // heavy box: big, two steel straps round it
            const Box b = box(0.76f, 0.64f, 0.5f);
            for (float t : {0.3f, 0.7f}) {
                const float x = b.x0 + t * (b.x1 - b.x0), w = 0.08f;
                Fill(dl, {P(x - w, b.y0), P(x + w, b.y0), P(x + w, b.y1), P(x - w, b.y1)}, k.ink);
                Fill(dl, {P(x - w, b.y0), P(x - w + b.dx, b.y0 - b.dy), P(x + w + b.dx, b.y0 - b.dy), P(x + w, b.y0)}, k.ink);
            }
            break;
        }
        default: {  // barrel: a drum with two hoops, its lid lit, the bung on it
            const float rx = 0.55f, ry = 0.2f, top = -0.62f, bottom = 0.68f;
            std::vector<ImVec2> all = arc(0.0f, top, rx, ry, kPi, kTwoPi, false);
            for (const ImVec2& p : arc(0.0f, bottom, rx, ry, 0.0f, kPi, false)) all.push_back(p);
            Border(dl, {all}, edge, k.ink, true);
            Fill(dl, all, k.ink);
            Fill(dl, Inset(all, seam * 0.5f), k.paper);
            const float a = std::acos(0.25f / rx);
            std::vector<ImVec2> dark = arc(0.0f, top, rx, ry, -a, 0.0f, false);
            for (const ImVec2& p : arc(0.0f, bottom, rx, ry, 0.0f, a, false)) dark.push_back(p);
            Fill(dl, Inset(dark, seam * 0.5f), k.shade);
            for (float y : {-0.16f, 0.26f}) {
                const auto hoop = arc(0.0f, y, rx, ry, 0.0f, kPi, false);
                dl->AddPolyline(hoop.data(), static_cast<int>(hoop.size()), k.ink, ImDrawFlags_None, seam);
            }
            const auto lid = arc(0.0f, top, rx, ry, 0.0f, kTwoPi, true);
            Fill(dl, Inset(lid, -seam * 0.5f), k.ink);
            Fill(dl, Inset(lid, seam * 0.5f), k.lit);
            Fill(dl, arc(0.18f, top, 0.09f, 0.045f, 0.0f, kTwoPi, true), k.ink);
            break;
        }
    }
}

// A weapon from its right side, muzzle to the right, from its baked model (world/WeaponBake.h):
// the triangles are rasterised once into a grid seen from the right (+x is the weapon's left, so the
// nearest face is the one with the smallest x), each cell grey by how its face turns to a light above
// and to the left, darker where the face behind a cell jumps (two parts meeting). The cells are kept
// as runs along each row; the icon draws the runs fitted into `box` pixels, over the black border.
namespace {

struct WeaponIconRun {
    uint16_t row, c0, c1;  // cells [c0, c1) of `row`
    uint8_t  grey;
};
struct WeaponIconGrid {
    int                        cols = 0, rows = 0;
    std::vector<WeaponIconRun> faces, solid;  // solid: the silhouette, one grey
};

WeaponIconGrid MakeWeaponIcon(WeaponModel model) {
    WeaponIconGrid           g;
    const WeaponBake&        bake = WeaponBakes::Get(model);
    std::vector<glm::vec3>   p, n;
    glm::vec2                lo(1e9f), hi(-1e9f);  // (z, y)
    for (const WeaponBakeChunk& c : bake.chunks) {
        for (uint32_t i : c.indices) {
            const float* v = &c.vertices[static_cast<size_t>(i) * 8];
            p.emplace_back(v[0], v[1], v[2]), n.emplace_back(v[3], v[4], v[5]);
            lo = glm::min(lo, glm::vec2(v[2], v[1])), hi = glm::max(hi, glm::vec2(v[2], v[1]));
        }
    }
    if (p.empty() || hi.x <= lo.x || hi.y <= lo.y) return g;
    g.cols           = 128;
    const float cell = (hi.x - lo.x) / static_cast<float>(g.cols);
    g.rows           = std::clamp(static_cast<int>(std::ceil((hi.y - lo.y) / cell)), 4, 128);
    std::vector<float> depth(static_cast<size_t>(g.cols * g.rows), 1e9f), light(depth.size(), 0.0f);
    const glm::vec3    toLight = glm::normalize(glm::vec3(-0.6f, 0.65f, -0.35f));  // towards the viewer, up, screen left
    for (size_t t = 0; t + 2 < p.size(); t += 3) {
        glm::vec2 s[3];
        for (int k = 0; k < 3; ++k) s[k] = glm::vec2((p[t + k].z - lo.x) / cell, (hi.y - p[t + k].y) / cell);
        const float area = (s[1].x - s[0].x) * (s[2].y - s[0].y) - (s[2].x - s[0].x) * (s[1].y - s[0].y);
        if (std::abs(area) < 1e-6f) continue;
        glm::vec3 nf = glm::normalize(glm::cross(p[t + 1] - p[t], p[t + 2] - p[t]));
        if (nf.x > 0.0f) nf = -nf;  // the side the viewer sees
        const float lit = std::max(glm::dot(nf, toLight), 0.0f);
        const int   x0 = std::max(0, static_cast<int>(std::floor(std::min({s[0].x, s[1].x, s[2].x}))));
        const int   x1 = std::min(g.cols - 1, static_cast<int>(std::ceil(std::max({s[0].x, s[1].x, s[2].x}))));
        const int   y0 = std::max(0, static_cast<int>(std::floor(std::min({s[0].y, s[1].y, s[2].y}))));
        const int   y1 = std::min(g.rows - 1, static_cast<int>(std::ceil(std::max({s[0].y, s[1].y, s[2].y}))));
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const glm::vec2 q(static_cast<float>(x) + 0.5f, static_cast<float>(y) + 0.5f);
                const float     w0 = ((s[1].x - q.x) * (s[2].y - q.y) - (s[2].x - q.x) * (s[1].y - q.y)) / area;
                const float     w1 = ((s[2].x - q.x) * (s[0].y - q.y) - (s[0].x - q.x) * (s[2].y - q.y)) / area;
                const float     w2 = 1.0f - w0 - w1;
                if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f) continue;
                const float d = w0 * p[t].x + w1 * p[t + 1].x + w2 * p[t + 2].x;
                float&      at = depth[static_cast<size_t>(y * g.cols + x)];
                if (d < at) at = d, light[static_cast<size_t>(y * g.cols + x)] = lit;
            }
        }
    }
    auto filled = [&](int x, int y) { return x >= 0 && y >= 0 && x < g.cols && y < g.rows && depth[static_cast<size_t>(y * g.cols + x)] < 1e8f; };
    auto greyAt = [&](int x, int y) -> uint8_t {
        const size_t i     = static_cast<size_t>(y * g.cols + x);
        const int    level = std::clamp(static_cast<int>(light[i] * 5.0f), 0, 4);  // five greys, so rows merge into runs
        const float  grey  = 120.0f + 29.0f * static_cast<float>(level);
        // A seam: the face behind the cell above or to the left is more than 1.5 cm further or nearer.
        bool seam = false;
        for (glm::ivec2 o : {glm::ivec2(-1, 0), glm::ivec2(0, -1)}) {
            if (filled(x + o.x, y + o.y) && std::abs(depth[static_cast<size_t>((y + o.y) * g.cols + x + o.x)] - depth[i]) > 0.015f) seam = true;
        }
        return static_cast<uint8_t>(seam ? grey * 0.55f : grey);
    };
    for (int y = 0; y < g.rows; ++y) {
        for (int x = 0; x < g.cols;) {
            if (!filled(x, y)) { ++x; continue; }
            int end = x;
            while (end < g.cols && filled(end, y)) ++end;
            g.solid.push_back({static_cast<uint16_t>(y), static_cast<uint16_t>(x), static_cast<uint16_t>(end), 0});
            for (int a = x; a < end;) {
                const uint8_t grey = greyAt(a, y);
                int           b    = a + 1;
                while (b < end && greyAt(b, y) == grey) ++b;
                g.faces.push_back({static_cast<uint16_t>(y), static_cast<uint16_t>(a), static_cast<uint16_t>(b), grey});
                a = b;
            }
            x = end;
        }
    }
    return g;
}

const WeaponIconGrid& WeaponIcon(WeaponModel model) {
    static std::vector<std::unique_ptr<WeaponIconGrid>> made(static_cast<size_t>(WeaponModel::Count));
    auto&                                               at = made[static_cast<size_t>(model)];
    if (!at) at = std::make_unique<WeaponIconGrid>(MakeWeaponIcon(model));
    return *at;
}

}  // namespace

static void DrawWeaponIcon(ImDrawList* dl, ImVec2 c, ImVec2 box, WeaponModel model, int alpha = 255) {
    const IconInk         k    = Inks(alpha);
    const float           edge = std::max(1.5f, box.y * 0.045f);
    const WeaponIconGrid& g    = WeaponIcon(model);
    if (g.cols == 0) {  // no bake: a plain block the weapon's length
        const ImVec2 a(c.x - box.x * 0.5f, c.y - box.y * 0.25f), b(c.x + box.x * 0.5f, c.y + box.y * 0.25f);
        dl->AddRectFilled(ImVec2(a.x - edge, a.y - edge), ImVec2(b.x + edge, b.y + edge), k.ink, edge);
        dl->AddRectFilled(a, b, k.paper);
        return;
    }
    const float  s = std::min(box.x / static_cast<float>(g.cols), box.y / static_cast<float>(g.rows));
    const ImVec2 o(c.x - 0.5f * s * static_cast<float>(g.cols), c.y - 0.5f * s * static_cast<float>(g.rows));
    auto rect = [&](const WeaponIconRun& r, ImVec2 by, ImU32 col) {
        dl->AddRectFilled(ImVec2(o.x + s * r.c0 + by.x, o.y + s * r.row + by.y), ImVec2(o.x + s * r.c1 + by.x, o.y + s * (r.row + 1) + by.y), col);
    };
    for (int i = 0; i < 12; ++i) {
        const float a = kTwoPi * static_cast<float>(i) / 12.0f;
        for (const WeaponIconRun& r : g.solid) rect(r, ImVec2(std::cos(a) * edge, std::sin(a) * edge), k.ink);
    }
    const ImU32 a = static_cast<ImU32>(std::clamp(alpha, 0, 255)) << IM_COL32_A_SHIFT;
    for (const WeaponIconRun& r : g.faces) rect(r, ImVec2(0.0f, 0.0f), a | IM_COL32(r.grey, r.grey, r.grey, 0));
}

// Unarmed: a fist seen from the front, knuckles up.
static void DrawFistIcon(ImDrawList* dl, ImVec2 c, float size, int alpha = 255) {
    const IconInk k = Inks(alpha);
    const float   s = size * 0.5f, edge = std::max(1.5f, size * 0.045f), seam = std::max(1.0f, size * 0.03f);
    struct Round {
        float x0, y0, x1, y1, r;
    };
    // The palm and the thumb across it; four fingers rolled on top.
    const Round parts[] = {{-0.55f, -0.2f, 0.5f, 0.75f, 0.22f}, {-0.62f, 0.12f, 0.2f, 0.42f, 0.15f}, {-0.6f, -0.62f, -0.3f, -0.08f, 0.14f},
                           {-0.3f, -0.7f, 0.0f, -0.08f, 0.14f}, {0.0f, -0.68f, 0.3f, -0.08f, 0.14f},  {0.3f, -0.58f, 0.56f, -0.08f, 0.13f}};
    auto rect = [&](const Round& r, float grow, ImU32 col, ImVec2 by) {
        dl->AddRectFilled(ImVec2(c.x + r.x0 * s - grow + by.x, c.y + r.y0 * s - grow + by.y), ImVec2(c.x + r.x1 * s + grow + by.x, c.y + r.y1 * s + grow + by.y), col, r.r * s + grow);
    };
    for (int i = 0; i < 12; ++i) {
        const float a = kTwoPi * static_cast<float>(i) / 12.0f;
        for (const Round& r : parts) rect(r, 0.0f, k.ink, ImVec2(std::cos(a) * edge, std::sin(a) * edge));
    }
    rect(parts[0], -seam * 0.5f, k.paper, ImVec2(0.0f, 0.0f));
    for (int i = 2; i < 6; ++i) {
        rect(parts[i], 0.0f, k.ink, ImVec2(0.0f, 0.0f));
        rect(parts[i], -seam * 0.5f, k.lit, ImVec2(0.0f, 0.0f));
    }
    rect(parts[1], 0.0f, k.ink, ImVec2(0.0f, 0.0f));
    rect(parts[1], -seam * 0.5f, k.shade, ImVec2(0.0f, 0.0f));
}

void GameLayer::UpdateWeaponWheel(float dt) {
    auto&      input = se::InputManager::Get();
    auto&      pads  = se::GamepadManager::Get();
    const bool bumper = !dev_.demo && pads.GetFirstConnectedId() >= 0 && pads.IsButtonDown(se::Gamepad::LeftBumper);
    const bool down  = keyDown_[se::Key::Tab] || bumper;
    if (down) {
        if (wheel_.held < 0.0f) wheel_.pad = bumper;
        wheel_.held = wheel_.held < 0.0f ? 0.0f : wheel_.held + dt;
        if (!wheel_.open && wheel_.held >= kWheelOpenAfter && wheel_.held < 1e5f && (state_.mouseCaptured || wheel_.pad) && !dev_.demo && !sim_.Player().InVehicle()) {
            wheel_.open    = true;
            wheel_.pointer = glm::vec2(0.0f);
            const WeaponModel now = sim_.Player().Equipped() == WeaponKind::None ? WeaponModel::None : sim_.Player().EquippedModel();
            wheel_.hover          = 0;
            for (int i = 1; i < kWheelSlices; ++i) wheel_.hover = WheelModel(i) == now ? i : wheel_.hover;
        }
        if (!wheel_.open) return;
        // The pointer: where the mouse has gone since the wheel opened, kept inside the ring.
        wheel_.pointer += glm::vec2(input.GetMouseDelta());
        // Or where the right stick points, while it is pushed (let go, the slice stays).
        if (wheel_.pad) {
            const glm::vec2 stick(pads.GetAxis(se::Gamepad::RightX), pads.GetAxis(se::Gamepad::RightY));
            if (glm::length(stick) > 0.45f) wheel_.pointer = glm::normalize(stick) * 140.0f;
        }
        if (glm::length(wheel_.pointer) > 140.0f) wheel_.pointer = glm::normalize(wheel_.pointer) * 140.0f;
        if (glm::length(wheel_.pointer) > 28.0f) {
            const float a = std::atan2(wheel_.pointer.x, -wheel_.pointer.y);  // 0 straight up, clockwise
            wheel_.hover  = (static_cast<int>(std::round(a / (kTwoPi / kWheelSlices))) + kWheelSlices) % kWheelSlices;
        }
        const int keys[kWheelSlices] = {se::Key::D1, se::Key::D2, se::Key::D3, se::Key::D4, se::Key::D5, se::Key::D6, se::Key::D7, se::Key::D8, se::Key::D9, se::Key::D0};
        for (int i = 0; i < kWheelSlices; ++i) {
            if (!Pressed(keys[i])) continue;
            wheel_.pick = static_cast<int>(WheelModel(i));
            wheel_.open = false;
            wheel_.held = 1e6f;  // closed by the key: letting go of Tab does nothing more
        }
        return;
    }
    if (wheel_.held >= 0.0f && wheel_.held < 1e5f) {
        if (wheel_.open) {
            if (wheel_.hover >= 0) wheel_.pick = static_cast<int>(WheelModel(wheel_.hover));
        } else if (wheel_.pad) {
            padThrow_ = true;  // the bumper, tapped: throw what is held
        } else if (!(ImGui::GetCurrentContext() && ImGui::GetIO().WantTextInput)) {  // (Tab in a text field is the field's)
            state_.mouseCaptured = !state_.mouseCaptured;  // a tap
            input.SetCursorMode(state_.mouseCaptured ? se::CursorMode::Locked : se::CursorMode::Normal);
        }
    }
    wheel_.held = -1.0f;
    wheel_.open = false;
}

void GameLayer::DrawWeaponWheel(ImDrawList* dl, const glm::vec2& centre) {
    // Straight on the picture, as the rest of the HUD: each weapon as its pictogram round a ring,
    // the one under the pointer bigger and full, the others dimmed; its rounds under each, the
    // number key under that, the name of the one pointed at in the middle.
    const ImVec2      c(centre.x, centre.y);
    const float       ring = 200.0f, step = kTwoPi / kWheelSlices;
    Character&        p    = sim_.Player();
    const WeaponModel now  = p.Equipped() == WeaponKind::None ? WeaponModel::None : p.EquippedModel();
    auto centred = [&](float x, float y, float size, ImU32 col, const char* s, int alpha) {
        const ImVec2 ext = ImGui::GetFont()->CalcTextSizeA(size, 1e6f, 0.0f, s);
        OutlinedText(dl, ImVec2(x - ext.x * 0.5f, y), size, col, s, alpha);
    };
    // A dark round backing under the whole wheel, out past the rounds and keys of the slot at the
    // bottom, so the pictograms read over a bright sky or a lit wall.
    dl->AddCircleFilled(c, ring + 75.0f, IM_COL32(0, 0, 0, 150), 96);
    dl->AddCircle(c, ring + 75.0f, IM_COL32(0, 0, 0, 200), 96, 2.0f);
    char buf[64];
    for (int i = 0; i < kWheelSlices; ++i) {
        const WeaponModel model = WheelModel(i);
        const bool        hot   = i == wheel_.hover;
        const int         alpha = hot ? 255 : 170;
        const float       grow  = hot ? 1.25f : 1.0f;
        const float       mid   = -0.5f * kPi + step * static_cast<float>(i);  // 0 straight up, then clockwise
        const float       x = c.x + std::cos(mid) * ring, y = c.y + std::sin(mid) * ring;
        if (model == WeaponModel::None) DrawFistIcon(dl, ImVec2(x, y - 8.0f), 40.0f * grow, alpha);
        else DrawWeaponIcon(dl, ImVec2(x, y - 8.0f), ImVec2(96.0f * grow, 36.0f * grow), model, alpha);
        const ImU32 white = static_cast<ImU32>(alpha) << IM_COL32_A_SHIFT | IM_COL32(255, 255, 255, 0);
        const ImU32 gold  = static_cast<ImU32>(alpha) << IM_COL32_A_SHIFT | IM_COL32(255, 220, 120, 0);
        if (model != WeaponModel::None) {
            int       reserve = 0;
            const int ammo    = sim_.RoundsOf(p, model, &reserve);
            const PropDef def = PropLibrary::Weapon(model);
            std::snprintf(buf, sizeof(buf), "%d  %d", ammo >= 0 ? ammo : def.weapon.magazine, ammo >= 0 ? reserve : def.weapon.reserve);
            centred(x, y + 14.0f * grow, 17.0f, white, buf, alpha);
        }
        std::snprintf(buf, sizeof(buf), model == now ? "[%d] na mão" : "[%d]", (i + 1) % 10);
        centred(x, y + 14.0f * grow + 20.0f, 14.0f, gold, buf, alpha);
    }
    const WeaponModel hot = wheel_.hover >= 0 ? WheelModel(wheel_.hover) : now;
    centred(c.x, c.y - 20.0f, 26.0f, IM_COL32(255, 255, 255, 255), hot == WeaponModel::None ? "Desarmado" : Weapons::Name(hot), 255);
    centred(c.x, c.y + 12.0f, 15.0f, IM_COL32(220, 220, 220, 255), "solte Tab para pegar", 255);
    // Where the pointer is (once it has moved off the middle, where the name is).
    if (glm::length(wheel_.pointer) > 28.0f) {
        dl->AddCircleFilled(ImVec2(c.x + wheel_.pointer.x * 0.5f, c.y + wheel_.pointer.y * 0.5f), 5.0f, IM_COL32(0, 0, 0, 255));
        dl->AddCircleFilled(ImVec2(c.x + wheel_.pointer.x * 0.5f, c.y + wheel_.pointer.y * 0.5f), 3.5f, IM_COL32(255, 220, 120, 255));
    }
}

void GameLayer::DrawHud() {
    if (!ready_) {
        ImGui::Begin("Locomotion Lab");
        if (loadStage_ < 0) {
            ImGui::TextWrapped("Could not start: %s", error_.c_str());
        } else {
            // What is being made, and how far along (the simulation counts for three of the seven steps).
            const float done = loadStage_ == 0 ? 0.0f : (3.0f + static_cast<float>(loadStage_ - 1)) / (3.0f + static_cast<float>(RenderWorld::kInitSteps));
            ImGui::Text("Loading: %s", LoadingWhat());
            ImGui::ProgressBar(loadStage_ == 0 ? -1.0f * static_cast<float>(ImGui::GetTime()) : done, ImVec2(320.0f, 0.0f));
        }
        ImGui::End();
        return;
    }
    if (!dev_.hud) return;
    ImGuiIO&    io = ImGui::GetIO();
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    // With ImGui viewports on, draw-list coordinates are desktop coordinates: everything here is
    // placed from the window's own corner, or the crosshair is off centre by the window's position.
    const ImVec2 origin = ImGui::GetMainViewport()->Pos;
    ImVec2       c(origin.x + io.DisplaySize.x * 0.5f, origin.y + io.DisplaySize.y * 0.5f);
    Character&  p = sim_.Player();

    // Crosshair: a dot normally, opening into four ticks when a weapon is up.
    bool  armed = p.Equipped() != WeaponKind::None;
    // ... and wider as the weapon loses its precision (Character::AimSpread: the body moving): the
    // ticks stand where a round may go, that angle brought to the screen.
    const float spreadPx = std::tan(p.AimSpread()) / std::max(std::tan(Radians(sim_.Camera().Fov()) * 0.5f), 0.05f) * io.DisplaySize.y * 0.5f;
    float gap   = armed ? 5.0f + p.Debug().aimAlpha * 3.0f + p.RecoilPitch() * 260.0f + spreadPx : 0.0f;
    if (p.tuning.god) dl->AddText(ImVec2(io.DisplaySize.x * 0.5f - 42.0f, 14.0f), IM_COL32(255, 215, 90, 235), "GOD MODE");
    if (fly_) dl->AddText(ImVec2(io.DisplaySize.x * 0.5f - 150.0f, 32.0f), IM_COL32(120, 220, 255, 235), "FLYING (V)   Space up   Ctrl down   Shift fast");
    if (p.tuning.endlessAmmo) dl->AddText(ImVec2(io.DisplaySize.x * 0.5f - 62.0f, 32.0f), IM_COL32(255, 215, 90, 235), "MUNICAO INFINITA");
    ImU32 col   = hitMarker_ > 0.0f ? IM_COL32(255, 70, 50, 255) : IM_COL32(255, 255, 255, 215);
    dl->AddCircleFilled(c, 1.6f, col);
    if (armed) {
        for (int i = 0; i < 4; ++i) {
            ImVec2 d(i == 0 ? 1.0f : i == 1 ? -1.0f : 0.0f, i == 2 ? 1.0f : i == 3 ? -1.0f : 0.0f);
            dl->AddLine(ImVec2(c.x + d.x * gap, c.y + d.y * gap), ImVec2(c.x + d.x * (gap + 7.0f), c.y + d.y * (gap + 7.0f)), col, 1.6f);
        }
    }
    if (hitMarker_ > 0.0f) {
        for (int i = 0; i < 4; ++i) {
            ImVec2 d(i & 1 ? 1.0f : -1.0f, i & 2 ? 1.0f : -1.0f);
            dl->AddLine(ImVec2(c.x + d.x * 8.0f, c.y + d.y * 8.0f), ImVec2(c.x + d.x * 15.0f, c.y + d.y * 15.0f), IM_COL32(255, 70, 50, 255), 2.0f);
        }
    }
    // LOCO_SHOW_WHEEL=<slice>: the wheel drawn open on that slice all along (pictures of it from
    // a scripted run, where nobody holds Tab).
    static const int showWheel = Env("LOCO_SHOW_WHEEL").empty() ? -1 : std::atoi(Env("LOCO_SHOW_WHEEL").c_str());
    if (showWheel >= 0 && !wheel_.open) wheel_.hover = std::min(showWheel, kWheelSlices - 1);
    if (wheel_.open || showWheel >= 0) DrawWeaponWheel(dl, {c.x, c.y});
    auto text = [&](float x, float y, ImU32 color, const std::string& s) {
        dl->AddText(ImVec2(x + 1.0f, y + 1.0f), IM_COL32(0, 0, 0, 200), s.c_str());
        dl->AddText(ImVec2(x, y), color, s.c_str());
    };
    // What "interact" would work now, shown where it is in the world: the key to press (the pad's
    // button with a pad in) drawn over the thing itself, its place in the world brought to the
    // screen, with what pressing it does beside it. (It used to be a line by the crosshair, the
    // same place whatever it spoke of.)
    const auto onScreen = [&](const glm::vec3& world, ImVec2& at) {
        const glm::vec4 clip = camera_.getProjectionMatrix(io.DisplaySize.x / std::max(io.DisplaySize.y, 1.0f)) * camera_.getViewMatrix() * glm::vec4(world, 1.0f);
        if (clip.w <= 0.05f) return false;  // behind the eye
        const glm::vec2 ndc = glm::vec2(clip) / clip.w;
        if (std::abs(ndc.x) > 0.96f || std::abs(ndc.y) > 0.94f) return false;
        at = ImVec2(origin.x + (ndc.x * 0.5f + 0.5f) * io.DisplaySize.x, origin.y + (0.5f - ndc.y * 0.5f) * io.DisplaySize.y);
        return true;
    };
    const bool onPad = se::GamepadManager::Get().GetFirstConnectedId() >= 0;
    const auto keyIcon = [&](const ImVec2& at, const std::string& label) {
        const float r = 12.0f;
        if (onPad) {
            dl->AddCircleFilled(at, r + 1.0f, IM_COL32(0, 0, 0, 170), 24);
            dl->AddCircleFilled(at, r, IM_COL32(40, 90, 200, 235), 24);
            dl->AddCircle(at, r, IM_COL32(255, 255, 255, 235), 24, 1.5f);
        } else {
            dl->AddRectFilled(ImVec2(at.x - r - 1.0f, at.y - r - 1.0f), ImVec2(at.x + r + 1.0f, at.y + r + 1.0f), IM_COL32(0, 0, 0, 170), 5.0f);
            dl->AddRectFilled(ImVec2(at.x - r, at.y - r), ImVec2(at.x + r, at.y + r), IM_COL32(30, 30, 34, 235), 4.0f);
            dl->AddRect(ImVec2(at.x - r, at.y - r), ImVec2(at.x + r, at.y + r), IM_COL32(255, 255, 255, 235), 4.0f, 0, 1.5f);
        }
        const char*  key  = onPad ? "X" : "E";
        const ImVec2 size = ImGui::CalcTextSize(key);
        dl->AddText(ImVec2(at.x - size.x * 0.5f, at.y - size.y * 0.5f), IM_COL32(255, 255, 255, 255), key);
        if (!label.empty()) text(at.x + r + 8.0f, at.y - ImGui::GetFontSize() * 0.5f, IM_COL32(255, 235, 150, 255), label);
    };
    bool shownInWorld = false;
    if (p.State() == BodyState::Locomotion && !p.InVehicle()) {
        ImVec2 at;
        if (const int fixture = sim_.FixtureCandidate(); fixture >= 0) {
            if (onScreen(sim_.FixtureHandle(fixture), at)) keyIcon(at, sim_.InteractPrompt()), shownInWorld = true;
        } else if (const int boot = sim_.TrunkCandidate(); boot >= 0 && sim_.PickedProp() < 0) {
            if (onScreen(sim_.GetCar(boot)->TrunkMouth() + kUp * 0.25f, at)) keyIcon(at, sim_.TrunkPrompt()), shownInWorld = true;
        } else if (const int cand = sim_.PickedProp(); cand >= 0 && sim_.Props()[static_cast<size_t>(cand)].body >= 0) {
            const glm::vec3 where = sim_.Physics().GetPose(sim_.Props()[static_cast<size_t>(cand)].body).pos + kUp * 0.12f;
            if (onScreen(where, at)) keyIcon(at, "pick up " + sim_.Props()[static_cast<size_t>(cand)].def.name), shownInWorld = true;
        }
    }

    // Status line, bottom left.
    char        buf[256];
    const char* weapon = p.Equipped() == WeaponKind::Pistol ? "Pistol" : p.Equipped() == WeaponKind::Rifle ? "Rifle" : "Unarmed";
    std::string held;
    if (p.TwoHandItem() >= 0) held = " | carrying " + sim_.Props()[p.TwoHandItem()].def.name;
    for (int s = 0; s < 2; ++s) {
        if (p.ItemInHand(static_cast<Side>(s)) >= 0) held += std::string(s == kLeft ? " | L: " : " | R: ") + sim_.Props()[p.ItemInHand(static_cast<Side>(s))].def.name;
    }
    std::snprintf(buf, sizeof(buf), "%s  %.1f m/s  |  %s %s%s", ToString(p.State()), glm::length(Flatten(p.Velocity())), weapon,
                  armed ? ("(" + std::to_string(p.Ammo()) + ")").c_str() : "", held.c_str());
    text(origin.x + 18.0f, origin.y + io.DisplaySize.y - 34.0f, IM_COL32(255, 255, 255, 235), buf);
    if (Car* car = sim_.PlayerCar()) {
        // Dashboard, bottom right.
        const VehicleTelemetry& t = car->vehicle.Telemetry();
        char gear[8];
        if (t.gear < 0) std::snprintf(gear, sizeof(gear), "R");
        else if (t.gear == 0) std::snprintf(gear, sizeof(gear), "N");
        else std::snprintf(gear, sizeof(gear), "%d", t.gear);
        std::snprintf(buf, sizeof(buf), "%3.0f km/h   %s   %4.0f rpm", t.speedKmh, gear, t.rpm);
        float x = origin.x + io.DisplaySize.x - 330.0f, y = origin.y + io.DisplaySize.y - 74.0f;
        dl->AddRectFilled(ImVec2(x - 12.0f, y - 8.0f), ImVec2(x + 312.0f, y + 58.0f), IM_COL32(0, 0, 0, 150), 6.0f);
        dl->AddText(ImGui::GetFont(), 24.0f, ImVec2(x, y), IM_COL32(255, 255, 255, 240), buf);
        std::snprintf(buf, sizeof(buf), "%s  motor %3.0f%%  lataria %.2f m  %s", car->def.model.c_str(), car->vehicle.EngineHealth() * 100.0f, car->body.MaxDent(),
                      t.wheelsOnGround == 0 ? "no ar" : "");
        dl->AddText(ImVec2(x, y + 32.0f), IM_COL32(255, 235, 150, 235), buf);
    } else if (armed && p.EquippedModel() != WeaponModel::None && p.EquippedModel() != WeaponModel::PropGun) {
        // The weapon in hand, bottom right: its name, rounds in it / spare, the reload as it goes.
        // (The test gun has its own box, top right.)
        const PropDef def = PropLibrary::Weapon(p.EquippedModel());
        const int     mag = def.weapon.magazine, ammo = p.Ammo(), spare = p.Reserve();
        float         x = origin.x + io.DisplaySize.x - 250.0f, y = origin.y + io.DisplaySize.y - 96.0f;
        dl->AddRectFilled(ImVec2(x - 14.0f, y - 10.0f), ImVec2(x + 232.0f, y + 78.0f), IM_COL32(0, 0, 0, 150), 6.0f);
        dl->AddText(ImVec2(x, y), IM_COL32(255, 235, 150, 240), Weapons::Name(p.EquippedModel()));
        const ImU32 roundsCol = ammo == 0 ? IM_COL32(255, 90, 70, 255) : ammo * 4 <= mag ? IM_COL32(255, 200, 90, 255) : IM_COL32(255, 255, 255, 245);
        std::snprintf(buf, sizeof(buf), "%d", ammo);
        dl->AddText(ImGui::GetFont(), 34.0f, ImVec2(x, y + 18.0f), roundsCol, buf);
        const float w = ImGui::GetFont()->CalcTextSizeA(34.0f, 1e6f, 0.0f, buf).x;
        std::snprintf(buf, sizeof(buf), "/ %d", spare);
        dl->AddText(ImGui::GetFont(), 22.0f, ImVec2(x + w + 8.0f, y + 28.0f), IM_COL32(210, 210, 210, 230), buf);
        if (p.Reloading()) {
            const float k = p.ReloadProgress();
            dl->AddRectFilled(ImVec2(x, y + 60.0f), ImVec2(x + 210.0f, y + 66.0f), IM_COL32(255, 255, 255, 50), 2.0f);
            dl->AddRectFilled(ImVec2(x, y + 60.0f), ImVec2(x + 210.0f * k, y + 66.0f), IM_COL32(255, 235, 150, 230), 2.0f);
            text(x + 120.0f, y + 2.0f, IM_COL32(255, 235, 150, 230), "recarregando");
        } else if (ammo == 0 && spare == 0) {
            text(x + 120.0f, y + 2.0f, IM_COL32(255, 90, 70, 255), "sem munição");
        } else if (ammo * 4 <= mag && spare > 0) {
            text(x + 120.0f, y + 2.0f, IM_COL32(255, 200, 90, 255), "[R] recarregar");
        }
    }
    if (!sim_.PlayerCar() && p.State() == BodyState::Locomotion && p.VehiclePhase() == CarPhase::None) {
        // Near a car door: say so.
        for (auto& carPtr : sim_.Cars()) {
            if (carPtr->NearestDoor(p.Position(), 2.6f) >= 0) {
                text(c.x + 22.0f, c.y + 36.0f, IM_COL32(255, 235, 150, 255), "[F] entrar no carro");
                break;
            }
        }
    }
    // The squad, said over each officer's head: its part in it, and what it is doing.
    if (dev_.showPolice && sim_.Police()) {
        static const char* kRole[]  = {"base de fogo", "flanco", "corta a fuga"};
        static const char* kState[] = {"parado", "indo para a cobertura", "escondido", "atirando", "em campo aberto", "buscando linha de tiro", "indo ao último lugar", "varrendo", "fugindo da granada", "de carro", "caído"};
        static const ImU32 kTint[]  = {IM_COL32(255, 226, 120, 255), IM_COL32(120, 220, 255, 255), IM_COL32(255, 150, 90, 255)};
        const glm::mat4    viewProj = camera_.getProjectionMatrix(io.DisplaySize.x / std::max(io.DisplaySize.y, 1.0f)) * camera_.getViewMatrix();
        // The way each officer is on, drawn on the floor (blue: found going round the player's line
        // of fire; grey: the shortest way), and the places ways went wrong lately (red).
        {
            auto screen = [&](const glm::vec3& w, ImVec2& out) {
                const glm::vec4 clip = viewProj * glm::vec4(w, 1.0f);
                if (clip.w <= 0.3f) return false;
                const glm::vec2 ndc = glm::vec2(clip) / clip.w;
                out = ImVec2(origin.x + (ndc.x * 0.5f + 0.5f) * io.DisplaySize.x, origin.y + (0.5f - ndc.y * 0.5f) * io.DisplaySize.y);
                return true;
            };
            const float floorY = sim_.Police()->Nav().Ground() + 0.05f;
            for (const Cop& cop : sim_.Police()->Cops()) {
                const Character* oc = sim_.GetCharacter(cop.character);
                if (!oc || cop.state == Cop::State::Down || cop.leg >= cop.path.size()) continue;
                glm::vec3 from = oc->Position();
                from.y         = floorY;
                for (size_t k = cop.leg; k < cop.path.size(); ++k) {
                    const glm::vec3 to{cop.path[k].x, floorY, cop.path[k].z};
                    ImVec2          a2, b2;
                    if (screen(from, a2) && screen(to, b2)) dl->AddLine(a2, b2, cop.flanked ? IM_COL32(90, 170, 255, 220) : IM_COL32(200, 200, 200, 180), 3.0f);
                    from = to;
                }
            }
            for (const glm::vec4& b : sim_.Police()->BadRoutes()) {
                ImVec2 c2;
                if (screen({b.x, floorY, b.y}, c2)) dl->AddCircle(c2, 14.0f, IM_COL32(255, 70, 60, 220), 20, 3.0f);
            }
            // Searching in file: the leader's footsteps (dots), who walks behind whom (yellow), and a
            // leader's sweep round a blind corner (an orange fan, the weapon's way now the thick line).
            const auto& cops = sim_.Police()->Cops();
            for (const PoliceSquad::File& f : sim_.Police()->Files()) {
                for (size_t k = 0; k < f.trail.size(); k += 2) {
                    ImVec2 c2;
                    if (screen({f.trail[k].x, floorY, f.trail[k].z}, c2)) dl->AddCircleFilled(c2, 3.0f, IM_COL32(255, 220, 90, 200));
                }
                for (size_t k = 0; k + 1 < f.who.size(); ++k) {
                    const Character* a = sim_.GetCharacter(cops[static_cast<size_t>(f.who[k])].character);
                    const Character* b = sim_.GetCharacter(cops[static_cast<size_t>(f.who[k + 1])].character);
                    ImVec2           a2, b2;
                    if (a && b && screen({a->Position().x, floorY, a->Position().z}, a2) && screen({b->Position().x, floorY, b->Position().z}, b2)) dl->AddLine(a2, b2, IM_COL32(255, 220, 90, 230), 3.0f);
                }
            }
            for (const Cop& cop : cops) {
                const Character* oc = sim_.GetCharacter(cop.character);
                if (!oc || cop.sweepFor <= 0.0f) continue;
                const glm::vec3 o{oc->Position().x, floorY, oc->Position().z};
                ImVec2          o2;
                if (!screen(o, o2)) continue;
                for (int k = 0; k <= 8; ++k) {
                    const float yaw = cop.sweepFrom + (cop.sweepTo - cop.sweepFrom) * static_cast<float>(k) / 8.0f;
                    ImVec2      e2;
                    if (screen(o + glm::vec3(std::sin(yaw), 0.0f, std::cos(yaw)) * 4.0f, e2)) dl->AddLine(o2, e2, IM_COL32(255, 150, 60, 120), 2.0f);
                }
                const glm::vec3 now = sim_.Police()->SweepPoint(cop, *oc);
                ImVec2          n2;
                if (screen(o + SafeNormalize(Flatten(now - o), kFwd) * 4.5f, n2)) dl->AddLine(o2, n2, IM_COL32(255, 120, 40, 255), 4.0f);
            }
            // The search's first look: the point behind where they were lost the fan opens from (a red
            // X), the way they were going (white), the fan's edges (thin orange), each line taken out
            // to its spot (thick orange), and the sweep's reach round its middle (grey).
            const PoliceSquad& sq = *sim_.Police();
            if (sq.Searching()) {
                // (Round the sweep's middle, which drifts the way they really are: a grey dot.)
                const glm::vec3 lk{sq.SearchCentre().x, floorY, sq.SearchCentre().z};
                const float     reach = sq.SearchRadius();
                {
                    ImVec2 c2;
                    if (screen(lk, c2)) dl->AddCircleFilled(c2, 7.0f, IM_COL32(200, 200, 200, 220));
                }
                for (int k = 0; k < 64; ++k) {
                    const float a0 = 6.2831853f * static_cast<float>(k) / 64.0f, a1 = 6.2831853f * static_cast<float>(k + 1) / 64.0f;
                    ImVec2      p0, p1;
                    if (screen(lk + glm::vec3(std::sin(a0), 0.0f, std::cos(a0)) * reach, p0) && screen(lk + glm::vec3(std::sin(a1), 0.0f, std::cos(a1)) * reach, p1)) dl->AddLine(p0, p1, IM_COL32(200, 200, 200, 150), 2.0f);
                }
                const glm::vec3 dir = sq.LostDir();
                if (glm::dot(dir, dir) > 0.5f) {
                    const glm::vec3 from{sq.FanFrom().x, floorY, sq.FanFrom().z}, lost{sq.LostFrom().x, floorY, sq.LostFrom().z};
                    const glm::vec3 side{-dir.z, 0.0f, dir.x};
                    ImVec2          f2, l2, e2;
                    if (screen(from, f2)) {
                        dl->AddLine(ImVec2(f2.x - 9.0f, f2.y - 9.0f), ImVec2(f2.x + 9.0f, f2.y + 9.0f), IM_COL32(255, 60, 50, 255), 4.0f);
                        dl->AddLine(ImVec2(f2.x - 9.0f, f2.y + 9.0f), ImVec2(f2.x + 9.0f, f2.y - 9.0f), IM_COL32(255, 60, 50, 255), 4.0f);
                        const float len = sq.tuning.fanBack + sq.tuning.fanReach;
                        for (float edge : {-sq.tuning.fanAngle, sq.tuning.fanAngle}) {
                            if (screen(from + (dir * std::cos(edge) + side * std::sin(edge)) * len, e2)) dl->AddLine(f2, e2, IM_COL32(255, 170, 80, 140), 2.0f);
                        }
                    }
                    if (screen(lost, l2) && screen(lost + dir * 4.0f, e2)) {
                        dl->AddCircleFilled(l2, 6.0f, IM_COL32(255, 255, 255, 230));
                        dl->AddLine(l2, e2, IM_COL32(255, 255, 255, 230), 3.0f);
                    }
                    for (const Cop& cop : cops) {
                        if (!cop.fanning) continue;
                        ImVec2 g2;
                        if (screen(from, f2) && screen({cop.fanGoal.x, floorY, cop.fanGoal.z}, g2)) {
                            dl->AddLine(f2, g2, IM_COL32(255, 140, 40, 240), 4.0f);
                            dl->AddCircle(g2, 10.0f, IM_COL32(255, 140, 40, 240), 16, 3.0f);
                        }
                    }
                }
            }
        }
        for (const Cop& cop : sim_.Police()->Cops()) {
            const Character* oc = sim_.GetCharacter(cop.character);
            if (!oc || cop.state == Cop::State::Down) continue;
            const glm::vec4 clip = viewProj * glm::vec4(oc->HeadWorld() + kUp * 0.34f, 1.0f);
            if (clip.w <= 0.3f || clip.w > 70.0f) continue;
            const glm::vec2 ndc = glm::vec2(clip) / clip.w;
            if (std::abs(ndc.x) > 0.98f || std::abs(ndc.y) > 0.96f) continue;
            // Who it is | its part | what it is doing | how it is (and what got to it).
            static const char* kKind[]  = {"firme", "novato", "veterano", "esquentado", "cauteloso"};
            static const char* kMood[]  = {"calmo", "atento", "com medo", "em pânico", "irritado", "com raiva", "furioso", "assustado"};
            static const char* kStim[]  = {"", "tiro rente", "ferido", "colega caído", "explosão", "granada", "na mira", "investida", "carro!", "descoberto", ""};
            char line[200];
            const bool planned = sim_.Police()->Alerted() && !sim_.Police()->Searching();
            const auto& files = sim_.Police()->Files();
            const bool  inLine = cop.file >= 0 && cop.file < static_cast<int>(files.size()) && files[static_cast<size_t>(cop.file)].who.size() > 1;
            const char* filed  = cop.fanning ? "leque: vai na direcao da fuga" : cop.sweepFor > 0.0f ? "agachado, varre a esquina" : !inLine ? nullptr : cop.rank == 0 ? "lidera a fila" : cop.rank == 1 ? "2º da fila" : "3º da fila";
            const char* doing = cop.dodgeFor > 0.0f ? "saindo da frente do carro" : cop.reactIn > 0.0f ? "surpreendido" : cop.backing ? "recuando" : cop.blind ? "atirando sem olhar"
                              : cop.steadyFor > 0.0f ? "parou para mirar" : filed ? filed : kState[static_cast<int>(cop.state)];
            const char* kind = kKind[static_cast<int>(sim_.Police()->Who(cop).Read())];
            const char* mood = kMood[static_cast<int>(sim_.Police()->How(cop).Read())];
            const char* stim = cop.stimulusAge < 2.5f ? kStim[static_cast<int>(cop.stimulus)] : "";
            // (Going in, its part is to stay up and cover, or to go.)
            const char* role = sim_.Police()->Order() == SquadOrder::Escalate ? (cop.suppress ? "cobre" : "entra") : kRole[static_cast<int>(cop.role)];
            if (planned) std::snprintf(line, sizeof line, "%s | %s | %s | %s%s%s", kind, role, doing, mood, *stim ? ": " : "", stim);
            else std::snprintf(line, sizeof line, "%s | %s | %s%s%s", kind, doing, mood, *stim ? ": " : "", stim);
            ImFont*      font = ImGui::GetFont();
            const float  size = std::clamp(22.0f * 10.0f / clip.w, 15.0f, 23.0f);
            const ImVec2 ext  = font->CalcTextSizeA(size, 1e6f, 0.0f, line);
            const ImVec2 at(origin.x + (ndc.x * 0.5f + 0.5f) * io.DisplaySize.x - ext.x * 0.5f, origin.y + (0.5f - ndc.y * 0.5f) * io.DisplaySize.y - ext.y);
            dl->AddRectFilled(ImVec2(at.x - 4.0f, at.y - 2.0f), ImVec2(at.x + ext.x + 4.0f, at.y + ext.y + 2.0f), IM_COL32(8, 10, 14, 150), 3.0f);
            dl->AddText(font, size, at, planned ? kTint[static_cast<int>(cop.role)] : IM_COL32(230, 230, 230, 255), line);
        }
        // The squad's order, under the caption.
        if (sim_.Police()->Alerted()) {
            static const char* kOrder[] = {"normal", "RECUAR", "IMPASSE (metade dos tiros)", "ENTRAR (um terco cobre)"};
            const PoliceSquad& squad    = *sim_.Police();
            char               line[160];
            std::snprintf(line, sizeof line, "esquadrao: %s ha %.0f s | visada limpa ha %.0f s", kOrder[static_cast<int>(squad.Order())], squad.OrderTime(), squad.ClearAgo());
            ImFont*      font = ImGui::GetFont();
            const ImVec2 ext  = font->CalcTextSizeA(21.0f, 1e6f, 0.0f, line);
            const ImVec2 at(origin.x + (io.DisplaySize.x - ext.x) * 0.5f, origin.y + 64.0f);
            dl->AddRectFilled(ImVec2(at.x - 10.0f, at.y - 5.0f), ImVec2(at.x + ext.x + 10.0f, at.y + ext.y + 5.0f), IM_COL32(0, 0, 0, 150), 5.0f);
            dl->AddText(font, 21.0f, at, squad.Order() == SquadOrder::Normal ? IM_COL32(220, 220, 220, 255) : IM_COL32(255, 140, 90, 255), line);
            if (squad.Searching()) {
                std::snprintf(line, sizeof line, "busca ha %.0f s | alcance %.0f m (encolhe: %.0f -> %.0f m em %.0f s)", squad.SearchTime(), squad.SearchRadius(), squad.tuning.searchFar, squad.tuning.searchNear, squad.tuning.searchNarrow);
                const ImVec2 ext2 = font->CalcTextSizeA(19.0f, 1e6f, 0.0f, line);
                const ImVec2 at2(origin.x + (io.DisplaySize.x - ext2.x) * 0.5f, at.y + ext.y + 14.0f);
                dl->AddRectFilled(ImVec2(at2.x - 10.0f, at2.y - 4.0f), ImVec2(at2.x + ext2.x + 10.0f, at2.y + ext2.y + 4.0f), IM_COL32(0, 0, 0, 150), 5.0f);
                dl->AddText(font, 19.0f, at2, IM_COL32(200, 200, 200, 255), line);
            }
        }
    }
    if (!caption_.empty()) {
        ImFont*     font = ImGui::GetFont();
        const float size = 26.0f;
        ImVec2      ext  = font->CalcTextSizeA(size, 1e6f, 0.0f, caption_.c_str());
        ImVec2      pos(origin.x + (io.DisplaySize.x - ext.x) * 0.5f, origin.y + 22.0f);
        dl->AddRectFilled(ImVec2(pos.x - 14.0f, pos.y - 8.0f), ImVec2(pos.x + ext.x + 14.0f, pos.y + ext.y + 8.0f), IM_COL32(0, 0, 0, 165), 6.0f);
        dl->AddText(font, size, pos, IM_COL32(255, 235, 150, 255), caption_.c_str());
    }
    // The cluster geometry's debug view (F9), named bottom left, outlined.
    if (const int view = se::ClusterRenderer::View(); view > 0) {
        static const char* const names[] = {"", "triangulos", "clusters", "grupos", "niveis (azul 0, ciano, verde, amarelo, vermelho)"};
        std::snprintf(buf, sizeof(buf), "Geometria em clusters: %s   (F9)", names[std::min(view, 4)]);
        ImFont*      font = ImGui::GetFont();
        const ImVec2 pos(origin.x + 24.0f, origin.y + io.DisplaySize.y - 48.0f);
        for (const ImVec2 o : {ImVec2(-1.5f, 0.0f), ImVec2(1.5f, 0.0f), ImVec2(0.0f, -1.5f), ImVec2(0.0f, 1.5f)})
            dl->AddText(font, 22.0f, ImVec2(pos.x + o.x, pos.y + o.y), IM_COL32(0, 0, 0, 255), buf);
        dl->AddText(font, 22.0f, pos, IM_COL32(255, 255, 255, 255), buf);
    }
    // The test gun in hand, top right (under the mission, when there is one): the load's picture and
    // the rounds, in the magazine and spare, straight on the picture (both outlined in black, they
    // read on any background). The mouse wheel changes the load.
    if (armed && p.EquippedModel() == WeaponModel::PropGun && !p.InVehicle()) {
        const LevelZone* zone  = sim_.GetLevel().ZoneAt(p.Position());
        const float      right = origin.x + io.DisplaySize.x - 24.0f;
        // (Below the tour's caption bar too, when one is up.)
        const float      top   = origin.y + (zone && zone->name == "apartment" ? 64.0f : 20.0f) + (caption_.empty() ? 0.0f : 52.0f);
        const float      h = 64.0f, icon = 58.0f, size = 38.0f;
        std::snprintf(buf, sizeof(buf), "%d  %d", p.Ammo(), p.Reserve());
        const ImVec2 ext  = ImGui::GetFont()->CalcTextSizeA(size, 1e6f, 0.0f, buf);
        const float  left = right - (12.0f + icon + 18.0f + ext.x + 14.0f);
        DrawLoadIcon(dl, ImVec2(left + 12.0f + 0.5f * icon, top + 0.5f * h), icon, sim_.PropGunLoad());
        const ImVec2 at(left + 12.0f + icon + 18.0f, top + 0.5f * (h - ext.y));
        OutlinedText(dl, at, size, p.Ammo() == 0 ? IM_COL32(255, 90, 70, 255) : IM_COL32(255, 255, 255, 255), buf);
        if (p.Reloading()) {
            dl->AddRectFilled(ImVec2(left, top + h + 3.0f), ImVec2(left + (right - left) * p.ReloadProgress(), top + h + 6.0f), IM_COL32(255, 255, 255, 200), 1.0f);
        }
    }
    // What the interact key would do now, under the crosshair; and the mission's step in hand,
    // in the place it belongs to.
    // (Off the screen, or nothing in the world to put it on (a sip of what is in the hand): by the crosshair.)
    if (const std::string prompt = sim_.InteractPrompt(); !prompt.empty() && !shownInWorld) {
        const std::string line = std::string(onPad ? "[X]  " : "[E]  ") + prompt;
        text(c.x - 3.3f * static_cast<float>(line.size()), c.y + 46.0f, IM_COL32(255, 255, 255, 240), line.c_str());
    }
    if (const LevelZone* zone = sim_.GetLevel().ZoneAt(sim_.Player().Position()); zone && zone->name == "apartment") {
        const Mission& mission = sim_.CurrentMission();
        const std::string head = mission.title + (mission.Complete() ? "  (done)" : "  (" + std::to_string(mission.at + 1) + " of " + std::to_string(mission.steps.size()) + ")");
        text(origin.x + io.DisplaySize.x - 330.0f, origin.y + 16.0f, IM_COL32(255, 235, 150, 255), head.c_str());
        if (!mission.Complete()) text(origin.x + io.DisplaySize.x - 330.0f, origin.y + 34.0f, IM_COL32(235, 235, 235, 240), mission.Now().c_str());
    }
    if (state_.paused) text(c.x - 28.0f, origin.y + 40.0f, IM_COL32(255, 220, 90, 255), "PAUSED");
    if (state_.timeScale != 1.0f) {
        std::snprintf(buf, sizeof(buf), "time x%.2f", state_.timeScale);
        text(c.x - 28.0f, origin.y + 58.0f, IM_COL32(255, 220, 90, 255), buf);
    }
    if (state_.showHelp) {
        const char* lines[] = {
            "WASD walk   Mouse look   Shift sprint (jog after, until you stop)   C crouch   Space jump",
            "E pick up   G drop   Q cover   1 pistol   2 rifle   3 holster   R reload",
            "Tab (hold) weapon wheel: point with the mouse, let go to take it   RMB aim   LMB fire / throw   mouse wheel: what the prop gun fires",
            "K ragdoll test   F5 reset level   F3 god mode   F4 endless rounds   V fly   M mute   F1 debug panels   F2 skeleton   Tab (tap) free the mouse   P pause   H hide this",
            "Pads by the spawn: apartment (blue), night yard (green)   N night vision   L torch",
            "Controller: sticks move / look   L3 run   A jump   B crouch   X pick up   Y car   RB cover   LT aim   RT fire",
            "            LB (hold) weapon wheel, (tap) throw   D-pad: up reload, down drop, right next weapon, left holster   Start pause",
        };
        float y = 14.0f;
        for (const char* l : lines) {
            text(origin.x + 18.0f, origin.y + y, IM_COL32(235, 235, 235, 230), l);
            y += 17.0f;
        }
    }
    if (const LevelScene* sc = sim_.GetLevel().scene.get()) {
        const auto& st = render_.SceneStats();
        char        milo[256];
        std::snprintf(milo, sizeof milo,
                      "Scene: %s  |  MILO Room: %s (%d visible)  |  Instances drawn: %d/%d  |  Culled: %d portal, %d LOD",
                      sc->name.c_str(), st.activeRoom.empty() ? "exterior" : st.activeRoom.c_str(), st.visibleRooms,
                      st.drawn, st.instances, st.culledByPortal, st.culledByDistance);
        const float by = origin.y + io.DisplaySize.y - 56.0f;
        dl->AddRectFilled({origin.x + 14.0f, by - 4.0f}, {origin.x + 760.0f, by + 20.0f}, IM_COL32(10, 14, 20, 180), 4.0f);
        text(origin.x + 22.0f, by, IM_COL32(130, 235, 190, 255), milo);
    }
}

void GameLayer::DrawUi() {
    DrawHud();
    if (ready_ && state_.showUI) ui_->Draw(sim_, render_, state_);
    if (ready_ && bagFit_.Open()) {
        // The projection the scene was drawn with (se::Scene::OnRender: the framebuffer's sides),
        // not ImGui's display size: with the two apart, every marker and the gizmo were drawn off
        // what they stand for (user report 2026-12-06).
        const se::Window& window = se::Application::Get().GetWindow();
        const float       aspect = window.GetHeight() > 0 ? static_cast<float>(window.GetWidth()) / static_cast<float>(window.GetHeight()) : 1.0f;
        const ImVec2      ui     = ImGui::GetIO().DisplaySize;
        if (!bagFitSizeSaid_) {
            std::printf("## bag fit view: framebuffer %ux%u (aspect %.4f), ImGui %.0fx%.0f (aspect %.4f)\n", window.GetWidth(), window.GetHeight(), aspect, ui.x, ui.y,
                        ui.y > 0.0f ? ui.x / ui.y : 0.0f);
            std::fflush(stdout);
            bagFitSizeSaid_ = true;
        }
        bagFit_.Draw(sim_, camera_.getViewMatrix(), camera_.getProjectionMatrix(aspect));
    }
}

void GameLayer::OnRender() {
    se::Layer::OnRender();
    if (!scene_) return;
    struct Took {
        std::chrono::steady_clock::time_point from = std::chrono::steady_clock::now();
        float&                                into;
        ~Took() { into = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - from).count(); }
    } took{.into = traceSubmitMs_};
    using Clock   = std::chrono::steady_clock;
    auto       ms = [](Clock::time_point a, Clock::time_point b) { return std::chrono::duration<float, std::milli>(b - a).count(); };
    const auto t0 = Clock::now();
    auto       t1 = t0, t2 = t0, t3 = t0;
    if (ready_) {
        scene_->OnRender();
        t1 = Clock::now();
        DrawDebug();
        t2 = Clock::now();
        se::DebugRenderer::Get().Flush(camera_);
        t3 = Clock::now();
    }
    if (ownImGui_) {
        ownImGui_->Begin();
        DrawUi();
        ownImGui_->End();
    }
    traceRenderMs_[0] = ms(t0, t1), traceRenderMs_[1] = ms(t1, t2), traceRenderMs_[2] = ms(t2, t3), traceRenderMs_[3] = ms(t3, Clock::now());
}

void GameLayer::OnImGuiRender() {
    se::Layer::OnImGuiRender();
    if (ownImGui_) return;
    DrawUi();
}

// ------------------------------------------------------------------------------------------
void GameLayer::SampleImage() {
    std::vector<uint8_t> px;
    int                  w = 0, h = 0;
    if (!ReadFrontBuffer(px, w, h)) return;
    auto luma = [&](int x, int y) {
        const uint8_t* p = &px[(static_cast<size_t>(y) * w + x) * 3];
        return (0.2126f * p[0] + 0.7152f * p[1] + 0.0722f * p[2]) / 255.0f;
    };
    double sum = 0.0, sum2 = 0.0;
    int    n = 0, dark = 0, bright = 0;
    for (int y = 0; y < h; y += 4) {
        for (int x = 0; x < w; x += 4) {
            float l = luma(x, y);
            sum += l;
            sum2 += l * l;
            dark += l < 0.03f;
            bright += l > 0.97f;
            ++n;
        }
    }
    ImageSample s{};
    s.time   = static_cast<float>(realTime_);
    s.mean   = n ? static_cast<float>(sum / n) : 0.0f;
    s.stddev = n ? static_cast<float>(std::sqrt(std::max(0.0, sum2 / n - (sum / n) * (sum / n)))) : 0.0f;
    s.dark   = n ? static_cast<float>(dark) / n : 0.0f;
    s.bright = n ? static_cast<float>(bright) / n : 0.0f;
    // Is the character on screen and distinguishable? Compare the box around the player with a
    // band beside it.
    if (ready_) {
        Character& p      = sim_.Player();
        float      aspect = static_cast<float>(w) / static_cast<float>(std::max(h, 1));
        glm::mat4  vp     = camera_.getProjectionMatrix(aspect) * camera_.getViewMatrix();
        auto project = [&](const glm::vec3& world, glm::vec2& out) {
            glm::vec4 clip = vp * glm::vec4(world, 1.0f);
            if (clip.w <= 0.01f) return false;
            out = glm::vec2((clip.x / clip.w * 0.5f + 0.5f) * w, (clip.y / clip.w * 0.5f + 0.5f) * h);
            return true;
        };
        glm::vec2 feet, head;
        if (project(p.Position(), feet) && project(p.HeadWorld() + kUp * 0.15f, head)) {
            float half = std::abs(head.y - feet.y) * 0.16f;
            auto  mean = [&](float x0, float x1) {
                double acc = 0.0;
                int    cnt = 0;
                for (int y = static_cast<int>(std::min(feet.y, head.y)); y < static_cast<int>(std::max(feet.y, head.y)); y += 2) {
                    for (int x = static_cast<int>(x0); x < static_cast<int>(x1); x += 2) {
                        if (x < 0 || y < 0 || x >= w || y >= h) continue;
                        acc += luma(x, y);
                        ++cnt;
                    }
                }
                return cnt ? static_cast<float>(acc / cnt) : -1.0f;
            };
            float cx     = (feet.x + head.x) * 0.5f;
            float inside = mean(cx - half, cx + half), left = mean(cx - half * 5.0f, cx - half * 3.0f), right = mean(cx + half * 3.0f, cx + half * 5.0f);
            if (inside >= 0.0f && left >= 0.0f && right >= 0.0f) s.characterContrast = std::abs(inside - (left + right) * 0.5f);
        }
    }
    imageSamples_.push_back(s);
}

void GameLayer::RunDevHooks(float ts) {
    realTime_ += ts;
    render_.SetTorchClock(realTime_);
    ++frames_;
    // The first frames of the game, wall time: what they cost after the loading is over (work
    // left for the first draw: shaders, uploads) is part of the wait.
    if (frames_ <= 10) {
        std::printf("## start: frame %llu at %.2f s%c", static_cast<unsigned long long>(frames_),
                    std::chrono::duration<float>(std::chrono::steady_clock::now() - loadStarted_).count(), 10);
        if (frames_ == 10) {
            se::LoadProfile::Report(stdout, "## load (first frames):");
            PrintCacheStats("## load (to frame 10):");
        }
        std::fflush(stdout);
    }
    // LOCO_SMOKE_AT=x,y,z: a body of smoke there from the start (the picture checks: its shade).
    if (static bool smoked = false; !smoked && realTime_ > 0.4f) {
        smoked = true;
        float x = 0.0f, y = 0.0f, z = 0.0f;
        if (const std::string at = Env("LOCO_SMOKE_AT"); !at.empty() && std::sscanf(at.c_str(), "%f,%f,%f", &x, &y, &z) == 3) {
            render_.Fx().SmokeBody({x, y, z}, 4.5f, 40.0f, 1.4f, {0.034f, 0.032f, 0.03f});
        }
    }
    if (frames_ > 30) frameTimes_.push_back(ts * 1000.0f);  // skip the loading hitch
    if (frames_ > 30) {
        const auto& rs = se::Application::Get().GetRenderer().GetSceneRenderer().GetStats();
        if (rs.ShadowGpuMs > 0.0f) shadowGpu_.push_back(rs.ShadowGpuMs);
        if (rs.SceneGpuMs > 0.0f) depthGpu_.push_back(rs.DepthGpuMs), sceneGpu_.push_back(rs.SceneGpuMs), afterGpu_.push_back(rs.AfterGpuMs), prepassGpu_.push_back(rs.PrepassGpuMs), localGiGpu_.push_back(rs.LocalGiGpuMs);
        if (rs.CascadeCasters > 0) shadowCasters_ = rs.CascadeCasters, shadowCulled_ = rs.CascadeCulled, sunMapDrawn_ = rs.SunMapDrawn;
        drawCalls_ += rs.DrawCalls, drawObjects_ += rs.TotalObjects, drawOffScreen_ += rs.FrustumCulled, ++drawFrames_;
    }
    // LOCO_STATS or LOCO_CLUSTER_STATS: what the GPU chose of the cluster geometry, every 120
    // frames, and what the CPU works out it should have (the camera's list); and what of the
    // static meshes was made cluster geometry (se::AutoClusters).
    if (static const bool clusterStats = dev_.stats || !Env("LOCO_CLUSTER_STATS").empty(); clusterStats) {
        auto&                     scene = se::Application::Get().GetRenderer().GetSceneRenderer();
        se::ClusterRenderer::Stats c;
        if (scene.Clusters().TakeReport(c))
            std::printf("## clusters: copies %u, drawn %u clusters %llu triangles of %llu, shadows %u clusters %llu triangles, cpu %u clusters %llu triangles%s\n", c.Copies,
                        c.Clusters, static_cast<unsigned long long>(c.Triangles), static_cast<unsigned long long>(c.FullTriangles), c.ShadowClusters,
                        static_cast<unsigned long long>(c.ShadowTriangles), c.CpuClusters, static_cast<unsigned long long>(c.CpuTriangles), c.Overflow ? ", OVERFLOW" : "");
        if ((frames_ % 120 == 0 || frames_ == 30) && scene.Clusters().Copies() > 0) scene.Clusters().RequestReport();  // (early too: a slow frame rate)
        if (frames_ % 120 == 0 && se::AutoClusters::Enabled()) {
            const se::AutoClusterStats& a = scene.AutoClustering().Stats();
            std::string why;
            for (int k = 0; k < se::AutoClusterStats::kReasons; ++k)
                if (a.RefusedBy[k]) why += (why.empty() ? "" : ", ") + std::to_string(a.RefusedBy[k]) + " " + se::AutoClusterStats::ReasonName(k);
            std::printf("## auto clusters: ready %u (%llu triangles, %zu meshes in the renderer), building %u, refused %u%s%s%s, placed %u, declined %u, skinned made %u placed %u, bones %zu\n",
                        a.Ready, static_cast<unsigned long long>(a.Triangles), scene.Clusters().Meshes(), a.Building, a.Refused, why.empty() ? "" : " (", why.c_str(),
                        why.empty() ? "" : ")", a.Placed, a.Declined, a.SkinnedMade, a.SkinnedPlaced, scene.Clusters().Bones());
        }
    }
    if (Pressed(se::Key::F12)) SavePng("screenshot_" + std::to_string(screenshot_++) + ".png");
    if (!dev_.record.empty() && !recordFailed_ && frames_ > 3) {
        int w = 0, h = 0;
        if (ReadFrontBuffer(recordPixels_, w, h)) {
            if (!recorder_.IsOpen()) {
                recordFailed_ = !recorder_.Open(dev_.record, w, h, dev_.recordFps, dev_.recordKbps * 1000, dev_.recordHeight);
                if (recordFailed_) std::printf("## video: could not open '%s'\n", dev_.record.c_str());
            }
            // The simulation runs at 60 Hz; the video keeps every n-th frame.
            if (recorder_.IsOpen() && recordTick_++ % std::max(1, 60 / dev_.recordFps) == 0) recorder_.AddFrame(recordPixels_.data());
        }
    }
    if (!galleryShot_.empty() && galleryShot_ != "saved") {
        // The pose was reached last frame and is on screen now.
        SavePng(galleryShot_, std::max(1, static_cast<int>(ParseFloat(Env("LOCO_CAPTURE_SCALE"), 2.0f))));
        galleryShot_ = "saved";
        ++galleryStage_;
        galleryTime_ = 0.0f;
    }
    // LOCO_CAPTURE_EVERY=<n>: a picture every n frames (stepped one 60th of a second each with LOCO_RECORD).
    if (static const int every = static_cast<int>(ParseFloat(Env("LOCO_CAPTURE_EVERY"), 0.0f)); every > 0 && !dev_.captureDir.empty() && frames_ % every == 0) {
        char name[64];
        std::snprintf(name, sizeof(name), "/frame_%05d.png", frames_);
        SavePng(dev_.captureDir + name, std::max(1, static_cast<int>(ParseFloat(Env("LOCO_CAPTURE_SCALE"), 2.0f))));
    }
    if (!dev_.captureDir.empty() && nextCapture_ < dev_.captureTimes.size() && realTime_ >= dev_.captureTimes[nextCapture_]) {
        char name[64];
        std::snprintf(name, sizeof(name), "/shot_%02d.png", static_cast<int>(nextCapture_));
        // Where the camera was for it, to draw the same view again (LOCO_CAMERA=look:...).
        std::printf("## pose %d look:%.5f,%.5f,%.5f,%.5f,%.5f,%.5f%c", static_cast<int>(nextCapture_), lastEye_.x, lastEye_.y, lastEye_.z, lastLook_.x, lastLook_.y, lastLook_.z, 10);
        // The level's reading points in view: the scene's linear radiance there (no exposure, no
        // tone curve), the screen-space occlusion and its grain, and how far the depth buffer is from the point.
        const auto& scene = se::Application::Get().GetRenderer().GetSceneRenderer();
        if (!sim_.GetLevel().readings.empty()) {
            // And the sun they are lit by: the way its light goes, and that light (colour x intensity).
            const auto      sun   = scene.GetDirectionalLight();
            const glm::vec3 light = sun.Color * sun.Intensity;
            std::printf("## sun %d dir %.5f %.5f %.5f light %.5f %.5f %.5f%s%c", static_cast<int>(nextCapture_), sun.Direction.x, sun.Direction.y, sun.Direction.z, light.r,
                        light.g, light.b, sun.Active ? "" : " off", 10);
        }
        for (const auto& rd : sim_.GetLevel().readings) {
            const auto p = scene.ReadPoint(rd.pos, rd.r);
            if (!p.onScreen) continue;
            std::printf("## reading %d %s %.6f %.6f %.6f ao %.4f noise %.4f gap %.3f px %.0f %.0f%s%c", static_cast<int>(nextCapture_), rd.name.c_str(), p.radiance.r,
                        p.radiance.g, p.radiance.b, p.ao, p.aoNoise, p.depthGap, p.pixel.x, p.pixel.y, p.hidden ? " hidden" : "", 10);
        }
        // The torch's bounced light at the readings that say how they face, summed here patch by
        // patch with a ray to each (what the renderer's probes should come to between them).
        if (!render_.Torch().Patches().empty()) {
            const auto hidden = [this](const glm::vec3& a, const glm::vec3& b) {
                RayHit hit;
                return sim_.Physics().Raycast(a, b, hit, loco::Layer::Static, -1);
            };
            for (const auto& rd : sim_.GetLevel().readings) {
                if (glm::dot(rd.normal, rd.normal) < 0.5f || !scene.ReadPoint(rd.pos, rd.r).onScreen) continue;
                const glm::vec3 e = PatchLight(render_.Torch().Patches(), rd.pos + rd.normal * 0.08f, rd.normal, hidden);
                std::printf("## torch %d %s %.6f %.6f %.6f%c", static_cast<int>(nextCapture_), rd.name.c_str(), e.r, e.g, e.b, 10);
            }
            std::printf("## torch %d patches %d landed %.5f sent %.5f %.5f %.5f%c", static_cast<int>(nextCapture_), static_cast<int>(render_.Torch().Patches().size()),
                        render_.Torch().FluxLanded(), render_.Torch().FluxSent(1), render_.Torch().FluxSent(2), render_.Torch().FluxSent(3), 10);
        }
        SavePng(dev_.captureDir + name, std::max(1, static_cast<int>(ParseFloat(Env("LOCO_CAPTURE_SCALE"), 1.0f))));
        ++nextCapture_;
    }
    // (Not while the islands' frame times are measured: reading the picture back stalls a frame.)
    if (static const bool islandsPerf = Env("LOCO_ISLANDS_PERF") == "1"; dev_.stats && !islandsPerf && realTime_ >= nextImageSample_) {
        SampleImage();
        nextImageSample_ += 2.0f;
    }
    if (dev_.quitAt > 0.0f && realTime_ >= dev_.quitAt) {
        std::printf("## exit: quit at %.2f s, %llu frames%c", std::chrono::duration<float>(std::chrono::steady_clock::now() - loadStarted_).count(),
                    static_cast<unsigned long long>(frames_), 10);
        if (handKeys_ > 0) std::printf("## input: %d keys pressed by hand: not the scripted run%c", handKeys_, 10);
        std::fflush(stdout);
        dev_.quitAt = -1.0f;
        se::Application::Get().Close();
    }
}

void GameLayer::PrintStats() {
    std::vector<float> ft = frameTimes_;
    if (ft.empty()) return;
    std::sort(ft.begin(), ft.end());
    double sum = 0.0;
    for (float f : ft) sum += f;
    std::printf("## cars: %d triangles drawn of %d (levels of detail), particles %zu\n", render_.CarTrianglesDrawn(), render_.CarTrianglesFull(), render_.Fx().Count());
    std::printf("## frames=%zu avg_ms=%.3f p50_ms=%.3f p99_ms=%.3f max_ms=%.3f avg_fps=%.1f\n", ft.size(), sum / ft.size(), ft[ft.size() / 2],
                ft[static_cast<size_t>(0.99 * (ft.size() - 1))], ft.back(), 1000.0 * ft.size() / sum);
    if (std::vector<float> sg = shadowGpu_; !sg.empty()) {
        std::sort(sg.begin(), sg.end());
        double total = 0.0;
        for (float f : sg) total += f;
        std::printf("## sun shadows gpu avg_ms=%.3f p50_ms=%.3f | casters %u, left out %u, wide map %u%c", total / sg.size(), sg[sg.size() / 2], shadowCasters_, shadowCulled_, sunMapDrawn_, 10);
    }
    // The rest of the GPU's frame, pass by pass (the G-buffer and what is worked out from it, the
    // picture, then the glass, particles and lens).
    if (!sceneGpu_.empty()) {
        auto mean = [](const std::vector<float>& v) {
            double t = 0.0;
            for (float f : v) t += f;
            return v.empty() ? 0.0 : t / static_cast<double>(v.size());
        };
        std::printf("## passes gpu avg_ms: depth %.3f, scene %.3f (prepass %.3f), after %.3f, moving light's probes %.3f%c", mean(depthGpu_), mean(sceneGpu_), mean(prepassGpu_), mean(afterGpu_), mean(localGiGpu_), 10);
    }
    // The scene pass's draws a frame: what was submitted to it and how much of that was off the
    // screen (SceneRenderer's frustum culling, LOCO_FRUSTUM).
    if (drawFrames_ > 0)
        std::printf("## draws avg: calls %.0f, objects %.0f, off screen %.0f%c", drawCalls_ / drawFrames_, drawObjects_ / drawFrames_, drawOffScreen_ / drawFrames_, 10);
    std::vector<float> st = simTimes_;
    if (!st.empty()) {
        std::sort(st.begin(), st.end());
        // A hitch: a frame half as long again as the usual one, and over 20 ms.
        const float usual   = ft[ft.size() / 2];
        const auto  hitches = std::count_if(ft.begin(), ft.end(), [&](float f) { return f > 20.0f && f > usual * 1.5f; });
        std::printf("## sim p50_ms=%.3f p99_ms=%.3f max_ms=%.3f | hitches=%d\n", st[st.size() / 2], st[static_cast<size_t>(0.99 * (st.size() - 1))], st.back(),
                    static_cast<int>(hitches));
    }
    for (int i = 0; i < 2; ++i) {
        std::vector<float> v = phaseTimes_[i];
        if (v.empty()) continue;
        std::sort(v.begin(), v.end());
        double total = 0.0;
        for (float f : v) total += f;
        const auto over = [&](float ms) { return static_cast<int>(std::count_if(v.begin(), v.end(), [&](float f) { return f > ms; })); };
        std::printf("## %s frames=%zu avg_ms=%.2f p50=%.2f p95=%.2f p99=%.2f over20=%d over34=%d over50=%d\n", i ? "SPIN " : "STILL", v.size(), total / v.size(),
                    v[v.size() / 2], v[static_cast<size_t>(0.95 * (v.size() - 1))], v[static_cast<size_t>(0.99 * (v.size() - 1))], over(20.0f), over(34.0f), over(50.0f));
    }
    for (const auto& s : imageSamples_) {
        std::printf("## image t=%5.1f luma_mean=%.3f luma_std=%.3f dark=%.3f bright=%.3f character_contrast=%.3f\n", s.time, s.mean, s.stddev, s.dark,
                    s.bright, s.characterContrast);
    }
    if (ready_) {
        const auto& m = sim_.Player().Metrics();
        std::printf("## player state=%s pos=(%.2f %.2f %.2f) characters=%zu props=%zu bodies=%d sim_ms=%.3f\n", ToString(sim_.Player().State()),
                    sim_.Player().Position().x, sim_.Player().Position().y, sim_.Player().Position().z, sim_.Characters().size(), sim_.Props().size(),
                    sim_.Physics().BodyCount(), state_.simMs);
        (void)m;
    }
    std::fflush(stdout);
}


// ---- The archipelago's measure (LOCO_ISLANDS_PERF=1) ----------------------------------------
namespace {
float Percentile(std::vector<float> v, float p) {
    if (v.empty()) return 0.0f;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<size_t>(p * static_cast<float>(v.size() - 1) + 0.5f))];
}
}  // namespace

void GameLayer::IslandsPerf(float ts) {
    static const bool on = Env("LOCO_ISLANDS_PERF") == "1";
    const IslandMap*  map = sim_.GetLevel().islands.get();
    IslandsRender*    ir  = render_.Islands();
    if (!on || !map || !ir) return;
    struct Phase {
        const char* name;
        float       hold;  // s; 0: the fly-over's length
    };
    static const Phase kPhases[] = {{"chao", 8.0f}, {"ponte", 8.0f}, {"alto", 8.0f}, {"voo", 0.0f}};
    static int                phase = 0;
    static float              t = 0.0f, settled = -1.0f;
    static std::vector<float> ms;
    static int                drawsMax = 0;
    static size_t             trisMax  = 0;
    static float              worstSettle = 0.0f;
    struct Slow {
        float ms, at, sim, islands;
        int   uploads;
    };
    static std::vector<Slow> slow;  // the measured frames over 33 ms: when, and what the simulation and the islands' Frame() took in them
    const float               kSettle = 2.0f, kSpeed = 2.0f;  // the fly-over at twice its speed
    // Where the camera is.
    glm::vec3 eye{0.0f}, target{0.0f, 0.0f, 1.0f};
    auto      at = [&](const char* marker, float up, float ahead) {
        if (const auto* m = sim_.GetLevel().FindMarker(marker)) eye = m->pos + kUp * up, target = eye + DirFromYaw(m->yaw) * ahead - kUp * 1.0f;
    };
    switch (phase) {
        case 0: at("spawn", 1.7f, 30.0f); break;
        case 1: at("ilhas_ponte", 1.6f, 60.0f); break;
        case 2: {
            const glm::vec2 mid = map->spine[map->spine.size() / 2];
            eye                 = {map->mainCentre.x, 650.0f, map->mainCentre.y};
            target              = {mid.x, 0.0f, mid.y};
            break;
        }
        default: {
            const CameraKey k = map->FlightAt(t * kSpeed);
            eye = k.eye, target = k.target;
            break;
        }
    }
    char cam[200];
    std::snprintf(cam, sizeof cam, "look:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", eye.x, eye.y, eye.z, target.x, target.y, target.z);
    dev_.camera = cam;
    // What this frame took (the time since the last), once the view has had time to stream in.
    const auto& st   = ir->GetStats();
    const bool  held = kPhases[phase].hold > 0.0f;
    if (t > 0.0f && (!held || t >= kSettle)) {
        ms.push_back(ts * 1000.0f);
        if (ts * 1000.0f > 33.4f) slow.push_back({ts * 1000.0f, t, state_.simMs, st.frameMs, st.uploadsFrame});
        drawsMax = std::max(drawsMax, st.terrainDraws + st.plantDraws);
        trisMax  = std::max(trisMax, st.trianglesSubmitted);
    } else if (t > 0.0f) {
        worstSettle = std::max(worstSettle, ts * 1000.0f);
    }
    if (held && settled < 0.0f && st.queued == 0 && t > 0.0f) settled = t;
    if (held && t >= kSettle - ts && t < kSettle) ir->ResetWorst();  // the worst upload and Frame() of the measured part only
    t += ts;
    const float length = held ? kPhases[phase].hold : map->FlightLength() / kSpeed;
    if (t < length) return;
    // This view's numbers.
    {
        float sum = 0.0f;
        for (float f : ms) sum += f;
        const float avg = ms.empty() ? 0.0f : sum / static_cast<float>(ms.size());
        // 1% low: the frame rate of the worst 1% of frames, as an average of them.
        std::vector<float> sorted = ms;
        std::sort(sorted.begin(), sorted.end(), std::greater<float>());
        const size_t n1 = std::max<size_t>(1, sorted.size() / 100);
        float        w1 = 0.0f;
        for (size_t i = 0; i < n1 && i < sorted.size(); ++i) w1 += sorted[i];
        w1 /= static_cast<float>(std::max<size_t>(1, std::min(n1, sorted.size())));
        int over33 = 0, over50 = 0;
        for (float f : ms) over33 += f > 33.4f, over50 += f > 50.0f;
        std::printf("## islands_perf %-5s: %4zu frames, avg %5.2f ms (%3.0f fps), p50 %5.2f, p99 %5.2f, 1%% low %3.0f fps, max %6.2f ms, >33ms %d, >50ms %d | draws max %d, tris max %.2f M | "
                    "meshes %d, %.0f MB GPU, queue %d | worst upload %.2f ms, worst Frame() %.2f ms",
                    kPhases[phase].name, ms.size(), avg, avg > 0.0f ? 1000.0f / avg : 0.0f, Percentile(ms, 0.5f), Percentile(ms, 0.99f), w1 > 0.0f ? 1000.0f / w1 : 0.0f,
                    sorted.empty() ? 0.0f : sorted.front(), over33, over50, drawsMax, static_cast<double>(trisMax) / 1e6, st.resident, static_cast<double>(st.gpuBytes) / 1048576.0, st.queued,
                    st.worstUploadMs, st.worstFrameMs);
        if (held) std::printf(" | streamed in %.2f s, worst frame meanwhile %.1f ms", settled, worstSettle);
        std::printf("\n");
        std::sort(slow.begin(), slow.end(), [](const Slow& a, const Slow& b) { return a.ms > b.ms; });
        for (size_t i = 0; i < slow.size() && i < 4; ++i)
            std::printf("##   slow frame %.1f ms at %.2f s: simulation %.1f ms, islands Frame() %.2f ms, %d uploads\n", slow[i].ms, slow[i].at, slow[i].sim, slow[i].islands, slow[i].uploads);
        std::fflush(stdout);
    }
    ms.clear();
    slow.clear();
    t = 0.0f, settled = -1.0f, worstSettle = 0.0f, drawsMax = 0, trisMax = 0;
    ir->ResetWorst();
    if (++phase < static_cast<int>(sizeof(kPhases) / sizeof(kPhases[0]))) return;
    // Loading and memory.
    const auto&     tm  = map->timing;
    const MemoryNow mem = ProcessMemory();
    std::printf("## islands_perf load : %s; map %.1f km, %d x %d samples, %zu plants, %zu boxes; layout %.2f s, heights %.2f s, plants %.2f s, cache read %.2f s, cache write %.2f s (%.0f MB), %d threads; "
                "ground and plants made %.2f s; ready %.2f s\n",
                tm.fromCache ? "warm (from the cache)" : "cold (made anew)", map->params.sizeKm, map->samples, map->samples, map->plants.size(), sim_.GetLevel().boxes.size(), tm.layout,
                tm.heights, tm.plants, tm.cacheRead, tm.cacheWrite, static_cast<double>(tm.cacheBytes) / 1048576.0, tm.threads, ir->GetStats().initSeconds, readyIn_);
    const double gpuUsed = mem.gpuTotal ? static_cast<double>(static_cast<long long>(memoryAtStart_.gpuFree) - static_cast<long long>(mem.gpuFree)) / 1048576.0 : -1.0;
    std::printf("## islands_perf memory: RAM %.0f MB working set, %.0f MB private (%.0f MB more than before loading); GPU: this process %.0f MB (%+.0f MB since before loading), "
                "free memory of the card %+.0f MB since then, every program together (of %.0f MB); the map %.0f MB, ground tiles in physics %d\n",
                static_cast<double>(mem.workingSet) / 1048576.0, static_cast<double>(mem.privateBytes) / 1048576.0,
                static_cast<double>(static_cast<long long>(mem.privateBytes) - static_cast<long long>(memoryAtStart_.privateBytes)) / 1048576.0,
                static_cast<double>(mem.gpuOwn) / 1048576.0, static_cast<double>(static_cast<long long>(mem.gpuOwn) - static_cast<long long>(memoryAtStart_.gpuOwn)) / 1048576.0,
                -gpuUsed, static_cast<double>(mem.gpuTotal) / 1048576.0, static_cast<double>(map->Bytes()) / 1048576.0, sim_.Ground().Tiles());
    std::fflush(stdout);
    se::Application::Get().Close();
}

}  // namespace loco
