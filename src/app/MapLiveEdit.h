#pragma once

// MapLiveEdit.h - Bidirectional HTTP REST live-editing bridge (Blender <-> loco_lab, port 7890).
// Mounts /health, /scene, /scene/update, /scene/spawn, /scene/entity/<guid>, /scene/reload,
// /scene/sky, /camera, /game/{state,pause,quit} and /scene/outgoing onto a DevServer instance. RenderWorld callbacks are optional so
// the full live-edit HTTP protocol can also be verified headless inside loco_tests.

#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "app/DevServer.h"
#include "core/Json.h"
#include "sim/Simulation.h"

namespace loco {

struct LiveEditRenderHooks {
    std::function<void(const std::string& guid)> syncInstance;
    std::function<void()>                        rebuildScene;
    std::function<void()>                        rebuildBoxes;
    std::function<void()>                        rebuildFull;
    std::function<Json()>                        sceneStats;
    std::function<void(bool)>                    setPaused;  // POST /game/pause
    std::function<bool()>                        isPaused;
    std::function<void()>                        quit;  // POST /game/quit
    std::function<void()>                        applySky;  // POST /scene/sky: the level's sun, sky and clock changed
};

struct OutgoingChange {
    std::string guid;
    bool        hasPos = false, hasRot = false, hasScale = false;
    glm::vec3   pos{0.0f};
    glm::quat   rot{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3   scale{1.0f};
};

class MapLiveEdit {
   public:
    MapLiveEdit(Simulation& sim, LiveEditRenderHooks hooks = {});

    void Mount(DevServer& server);

    // Records an in-game transform change to be pulled back by Blender via GET /scene/outgoing.
    void PushOutgoing(const OutgoingChange& change);

   private:
    HttpResponse HandleHealth(const HttpRequest& req);
    HttpResponse HandleGetScene(const HttpRequest& req);
    HttpResponse HandleUpdate(const HttpRequest& req);
    HttpResponse HandleSpawn(const HttpRequest& req);
    HttpResponse HandleArchetype(const HttpRequest& req);
    HttpResponse HandleDelete(const HttpRequest& req);
    HttpResponse HandleReload(const HttpRequest& req);
    HttpResponse HandleSky(const HttpRequest& req);
    HttpResponse HandleGetCamera(const HttpRequest& req);
    HttpResponse HandleSetCamera(const HttpRequest& req);
    HttpResponse HandleGameState(const HttpRequest& req);
    HttpResponse HandleGamePause(const HttpRequest& req);
    HttpResponse HandleGameQuit(const HttpRequest& req);
    HttpResponse HandleDebugNav(const HttpRequest& req);
    HttpResponse HandleGetOutgoing(const HttpRequest& req);
    HttpResponse HandlePostOutgoing(const HttpRequest& req);

    bool ApplySingleUpdate(const Json& item, std::string& outGuid);

    Simulation&                 sim_;
    LiveEditRenderHooks         hooks_;
    std::mutex                  outgoingMu_;
    std::vector<OutgoingChange> outgoing_;
};

}  // namespace loco
