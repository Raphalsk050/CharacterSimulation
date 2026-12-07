#pragma once

// DevServer.h - Lightweight embedded HTTP/1.1 REST & static-file server for dev builds
// (MapLiveEdit on port 7890, RAG telemetry/widgets, MetadataEditor, and Workbench Web UI).
// Background worker threads never touch OpenGL or Bullet directly: handlers that mutate
// Simulation or RenderWorld dispatch onto the main thread via ExecuteOnMainThread() and
// wait for GameLayer::OnUpdate() to call DrainMainThread().

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace loco {

struct HttpRequest {
    std::string                                  method;
    std::string                                  path;
    std::string                                  query;
    std::string                                  body;
    std::unordered_map<std::string, std::string> headers;  // lower-cased header keys
};

struct HttpResponse {
    int         status      = 200;
    std::string contentType = "application/json; charset=utf-8";
    std::string body;

    static HttpResponse Json(const std::string& jsonBody, int code = 200) {
        return {code, "application/json; charset=utf-8", jsonBody};
    }
    static HttpResponse Error(int code, const std::string& message);
};

using HttpHandler = std::function<HttpResponse(const HttpRequest&)>;

class DevServer {
   public:
    DevServer();
    ~DevServer();
    DevServer(const DevServer&)            = delete;
    DevServer& operator=(const DevServer&) = delete;

    // Registers an exact path or prefix route (if path ends with '*', matches any suffix).
    // Empty method matches any HTTP verb (except OPTIONS, which is handled automatically for CORS).
    void Route(const std::string& method, const std::string& path, HttpHandler handler);

    // Serves static files from disk under urlPrefix (e.g. "/workbench" -> "<repo>/tools/workbench").
    void ServeDirectory(const std::string& urlPrefix, const std::string& diskDir);

    // Starts listening on bindAddr:port (pass port=0 to let the OS assign an ephemeral port).
    bool Start(uint16_t port = 7890, const std::string& bindAddr = "127.0.0.1", std::string* error = nullptr);
    void Stop();

    bool     Running() const { return running_.load(std::memory_order_acquire); }
    uint16_t Port() const { return boundPort_.load(std::memory_order_acquire); }

    // Runs a callback on the main thread (drained by DrainMainThread) and waits up to timeoutMs.
    HttpResponse ExecuteOnMainThread(std::function<HttpResponse()> fn, int timeoutMs = 3000);

    // Called once per frame on the main thread (GameLayer::OnUpdate). Cost is near-zero when idle.
    int DrainMainThread();

   private:
    struct RouteEntry {
        std::string method;
        std::string path;
        bool        prefix = false;
        HttpHandler handler;
    };
    struct StaticMount {
        std::string urlPrefix;
        std::string diskDir;
    };
    struct MainTask {
        std::packaged_task<HttpResponse()> task;
    };

    void         AcceptLoop();
    void         HandleClient(uintptr_t clientSock);
    HttpResponse Dispatch(const HttpRequest& req);
    bool         TryServeStatic(const std::string& reqPath, HttpResponse& out) const;

    std::atomic<bool>     running_{false};
    std::atomic<uint16_t> boundPort_{0};
    uintptr_t             listenSock_ = ~uintptr_t(0);
    std::thread           acceptThread_;

    mutable std::mutex       routesMu_;
    std::vector<RouteEntry>  routes_;
    std::vector<StaticMount> staticMounts_;

    std::mutex                        mainMu_;
    std::deque<std::shared_ptr<MainTask>> mainQueue_;
    std::atomic<int>                  pendingMain_{0};
};

// Minimal loopback HTTP/1.1 client (used by headless integration tests).
bool HttpClientRequest(const std::string& host, uint16_t port, const std::string& method, const std::string& path,
                       const std::string& body, int& outStatus, std::string& outBody, std::string* error = nullptr);

}  // namespace loco
