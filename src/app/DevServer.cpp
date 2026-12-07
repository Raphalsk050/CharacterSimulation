#include "app/DevServer.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
#endif

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

#include "core/Json.h"

namespace fs = std::filesystem;

namespace loco {

namespace {

#ifdef _WIN32
struct WsaGuard {
    bool ok = false;
    WsaGuard() {
        WSADATA d{};
        ok = WSAStartup(MAKEWORD(2, 2), &d) == 0;
    }
    ~WsaGuard() {
        if (ok) WSACleanup();
    }
};

bool EnsureWsa() {
    static WsaGuard guard;
    return guard.ok;
}

void CloseSock(uintptr_t& s) {
    if (s != ~uintptr_t(0)) {
        closesocket(static_cast<SOCKET>(s));
        s = ~uintptr_t(0);
    }
}
#endif

std::string Lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string Trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
    return s.substr(a, b - a);
}

const char* StatusText(int code) {
    switch (code) {
        case 200: return "OK";
        case 201: return "Created";
        case 204: return "No Content";
        case 400: return "Bad Request";
        case 403: return "Forbidden";
        case 404: return "Not Found";
        case 405: return "Method Not Allowed";
        case 500: return "Internal Server Error";
        case 503: return "Service Unavailable";
        case 504: return "Gateway Timeout";
        default: return "OK";
    }
}

std::string ContentTypeFor(const fs::path& p) {
    const std::string ext = Lower(p.extension().string());
    if (ext == ".html" || ext == ".htm") return "text/html; charset=utf-8";
    if (ext == ".js" || ext == ".mjs") return "application/javascript; charset=utf-8";
    if (ext == ".css") return "text/css; charset=utf-8";
    if (ext == ".json") return "application/json; charset=utf-8";
    if (ext == ".svg") return "image/svg+xml";
    if (ext == ".png") return "image/png";
    if (ext == ".jpg" || ext == ".jpeg") return "image/jpeg";
    if (ext == ".ico") return "image/x-icon";
    return "application/octet-stream";
}

#ifdef _WIN32
bool SendAll(SOCKET sock, const char* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        const int n = send(sock, data + sent, static_cast<int>(len - sent), 0);
        if (n <= 0) return false;
        sent += static_cast<size_t>(n);
    }
    return true;
}

bool RecvHttpMessage(SOCKET sock, std::string& rawHead, std::string& body) {
    rawHead.clear();
    body.clear();
    std::string buf;
    char        tmp[4096];
    size_t      headerEnd = std::string::npos;

    while (headerEnd == std::string::npos) {
        const int n = recv(sock, tmp, sizeof(tmp), 0);
        if (n <= 0) return false;
        buf.append(tmp, static_cast<size_t>(n));
        headerEnd = buf.find("\r\n\r\n");
        if (buf.size() > 65536 && headerEnd == std::string::npos) return false;
    }

    rawHead = buf.substr(0, headerEnd);
    body    = buf.substr(headerEnd + 4);

    // Read Content-Length if present.
    size_t             contentLength = 0;
    std::istringstream hs(rawHead);
    std::string        line;
    std::getline(hs, line);
    while (std::getline(hs, line)) {
        const size_t colon = line.find(':');
        if (colon == std::string::npos) continue;
        if (Lower(Trim(line.substr(0, colon))) == "content-length") {
            contentLength = static_cast<size_t>(std::strtoull(Trim(line.substr(colon + 1)).c_str(), nullptr, 10));
        }
    }
    if (contentLength > 16 * 1024 * 1024) return false;  // 16 MB safety cap

    while (body.size() < contentLength) {
        const int n = recv(sock, tmp, sizeof(tmp), 0);
        if (n <= 0) break;
        body.append(tmp, static_cast<size_t>(n));
    }
    if (body.size() > contentLength) body.resize(contentLength);
    return true;
}
#endif

}  // namespace

HttpResponse HttpResponse::Error(int code, const std::string& message) {
    loco::Json j = loco::Json::Object();
    j.Set("ok", loco::Json(false));
    j.Set("error", loco::Json(message));
    return {code, "application/json; charset=utf-8", j.Dump()};
}

DevServer::DevServer() = default;
DevServer::~DevServer() { Stop(); }

void DevServer::Route(const std::string& method, const std::string& path, HttpHandler handler) {
    std::lock_guard<std::mutex> lock(routesMu_);
    RouteEntry                  e;
    e.method = method;
    if (!path.empty() && path.back() == '*') {
        e.prefix = true;
        e.path   = path.substr(0, path.size() - 1);
    } else {
        e.path = path;
    }
    e.handler = std::move(handler);
    routes_.push_back(std::move(e));
}

void DevServer::ServeDirectory(const std::string& urlPrefix, const std::string& diskDir) {
    std::lock_guard<std::mutex> lock(routesMu_);
    std::string                 pref = urlPrefix;
    while (pref.size() > 1 && pref.back() == '/') pref.pop_back();
    staticMounts_.push_back({std::move(pref), diskDir});
}

bool DevServer::Start(uint16_t port, const std::string& bindAddr, std::string* error) {
#ifndef _WIN32
    if (error) *error = "DevServer is currently implemented for Windows Winsock2";
    return false;
#else
    if (running_.load(std::memory_order_acquire)) return true;
    if (!EnsureWsa()) {
        if (error) *error = "WSAStartup failed";
        return false;
    }

    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) {
        if (error) *error = "socket() failed";
        return false;
    }
    BOOL reuse = TRUE;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    if (inet_pton(AF_INET, bindAddr.c_str(), &addr.sin_addr) != 1) {
        closesocket(s);
        if (error) *error = "invalid bind address: " + bindAddr;
        return false;
    }
    if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        const int code = WSAGetLastError();
        closesocket(s);
        if (error) *error = "bind() failed on port " + std::to_string(port) + " (WSA " + std::to_string(code) + ")";
        return false;
    }
    if (listen(s, SOMAXCONN) != 0) {
        closesocket(s);
        if (error) *error = "listen() failed";
        return false;
    }

    sockaddr_in actual{};
    int         alen = sizeof(actual);
    if (getsockname(s, reinterpret_cast<sockaddr*>(&actual), &alen) == 0) {
        boundPort_.store(ntohs(actual.sin_port), std::memory_order_release);
    } else {
        boundPort_.store(port, std::memory_order_release);
    }

    listenSock_ = static_cast<uintptr_t>(s);
    running_.store(true, std::memory_order_release);
    acceptThread_ = std::thread(&DevServer::AcceptLoop, this);
    return true;
#endif
}

void DevServer::Stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) return;
#ifdef _WIN32
    CloseSock(listenSock_);
#endif
    if (acceptThread_.joinable()) acceptThread_.join();
    // Fail any pending main-thread tasks so blocked callers wake cleanly.
    std::deque<std::shared_ptr<MainTask>> leftover;
    {
        std::lock_guard<std::mutex> lock(mainMu_);
        leftover.swap(mainQueue_);
        pendingMain_.store(0, std::memory_order_release);
    }
    boundPort_.store(0, std::memory_order_release);
}

HttpResponse DevServer::ExecuteOnMainThread(std::function<HttpResponse()> fn, int timeoutMs) {
    if (!running_.load(std::memory_order_acquire)) return HttpResponse::Error(503, "dev server stopping");
    auto item = std::make_shared<MainTask>();
    item->task = std::packaged_task<HttpResponse()>(std::move(fn));
    auto fut   = item->task.get_future();
    {
        std::lock_guard<std::mutex> lock(mainMu_);
        mainQueue_.push_back(item);
        pendingMain_.fetch_add(1, std::memory_order_release);
    }
    if (fut.wait_for(std::chrono::milliseconds(timeoutMs)) != std::future_status::ready) {
        return HttpResponse::Error(504, "main thread timeout");
    }
    return fut.get();
}

int DevServer::DrainMainThread() {
    if (pendingMain_.load(std::memory_order_acquire) == 0) return 0;
    std::deque<std::shared_ptr<MainTask>> batch;
    {
        std::lock_guard<std::mutex> lock(mainMu_);
        batch.swap(mainQueue_);
        pendingMain_.store(0, std::memory_order_release);
    }
    int ran = 0;
    for (auto& item : batch) {
        item->task();
        ++ran;
    }
    return ran;
}

void DevServer::AcceptLoop() {
#ifdef _WIN32
    while (running_.load(std::memory_order_acquire)) {
        fd_set fds;
        FD_ZERO(&fds);
        SOCKET ls = static_cast<SOCKET>(listenSock_);
        if (ls == INVALID_SOCKET) break;
        FD_SET(ls, &fds);
        timeval tv{0, 50000};  // 50 ms poll so Stop() returns fast
        const int sel = select(0, &fds, nullptr, nullptr, &tv);
        if (sel <= 0 || !running_.load(std::memory_order_acquire)) continue;
        SOCKET cs = accept(ls, nullptr, nullptr);
        if (cs == INVALID_SOCKET) continue;
        // Handle client on a short-lived detached worker so concurrent requests don't block accept.
        std::thread([this, cs]() { HandleClient(static_cast<uintptr_t>(cs)); }).detach();
    }
#endif
}

void DevServer::HandleClient(uintptr_t clientSock) {
#ifdef _WIN32
    SOCKET sock = static_cast<SOCKET>(clientSock);
    DWORD  ms   = 3000;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&ms), sizeof(ms));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&ms), sizeof(ms));

    std::string rawHead, body;
    if (RecvHttpMessage(sock, rawHead, body)) {
        HttpRequest        req;
        std::istringstream hs(rawHead);
        std::string        reqLine;
        std::getline(hs, reqLine);
        reqLine = Trim(reqLine);
        std::istringstream rl(reqLine);
        std::string        target, version;
        rl >> req.method >> target >> version;

        const size_t qpos = target.find('?');
        if (qpos != std::string::npos) {
            req.path  = target.substr(0, qpos);
            req.query = target.substr(qpos + 1);
        } else {
            req.path = target;
        }
        std::string line;
        while (std::getline(hs, line)) {
            const size_t c = line.find(':');
            if (c != std::string::npos) req.headers[Lower(Trim(line.substr(0, c)))] = Trim(line.substr(c + 1));
        }
        req.body = std::move(body);

        HttpResponse resp = Dispatch(req);

        std::ostringstream out;
        out << "HTTP/1.1 " << resp.status << " " << StatusText(resp.status) << "\r\n";
        out << "Content-Type: " << resp.contentType << "\r\n";
        out << "Content-Length: " << resp.body.size() << "\r\n";
        out << "Access-Control-Allow-Origin: *\r\n";
        out << "Access-Control-Allow-Methods: GET, POST, PUT, PATCH, DELETE, OPTIONS\r\n";
        out << "Access-Control-Allow-Headers: Content-Type\r\n";
        out << "Connection: close\r\n\r\n";
        const std::string headerStr = out.str();
        SendAll(sock, headerStr.data(), headerStr.size());
        if (!resp.body.empty()) SendAll(sock, resp.body.data(), resp.body.size());
    }
    closesocket(sock);
#endif
}

bool DevServer::TryServeStatic(const std::string& reqPath, HttpResponse& out) const {
    std::lock_guard<std::mutex> lock(routesMu_);
    for (const StaticMount& m : staticMounts_) {
        if (reqPath != m.urlPrefix && reqPath.rfind(m.urlPrefix + "/", 0) != 0) continue;
        std::string rel = reqPath.size() > m.urlPrefix.size() ? reqPath.substr(m.urlPrefix.size()) : std::string();
        while (!rel.empty() && rel.front() == '/') rel.erase(rel.begin());
        if (rel.empty()) rel = "index.html";
        if (rel.find("..") != std::string::npos) {
            out = HttpResponse::Error(403, "path traversal denied");
            return true;
        }
        const fs::path  full = fs::path(m.diskDir) / rel;
        std::error_code ec;
        if (!fs::is_regular_file(full, ec)) return false;
        std::ifstream f(full, std::ios::binary);
        if (!f) return false;
        out.status      = 200;
        out.contentType = ContentTypeFor(full);
        out.body.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        return true;
    }
    return false;
}

HttpResponse DevServer::Dispatch(const HttpRequest& req) {
    if (req.method == "OPTIONS") return {204, "text/plain", ""};

    HttpHandler matched;
    {
        std::lock_guard<std::mutex> lock(routesMu_);
        for (const RouteEntry& r : routes_) {
            if (!r.method.empty() && r.method != req.method) continue;
            const bool pathOk = r.prefix ? (req.path.rfind(r.path, 0) == 0) : (req.path == r.path);
            if (pathOk) {
                matched = r.handler;
                break;
            }
        }
    }
    if (matched) return matched(req);

    if (req.method == "GET") {
        HttpResponse staticResp;
        if (TryServeStatic(req.path, staticResp)) return staticResp;
    }
    return HttpResponse::Error(404, "route not found: " + req.method + " " + req.path);
}

bool HttpClientRequest(const std::string& host, uint16_t port, const std::string& method, const std::string& path,
                       const std::string& body, int& outStatus, std::string& outBody, std::string* error) {
#ifndef _WIN32
    if (error) *error = "HttpClientRequest requires Windows Winsock2";
    return false;
#else
    if (!EnsureWsa()) {
        if (error) *error = "WSAStartup failed";
        return false;
    }
    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) {
        if (error) *error = "socket() failed";
        return false;
    }
    DWORD ms = 3000;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&ms), sizeof(ms));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&ms), sizeof(ms));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
        closesocket(s);
        if (error) *error = "invalid host";
        return false;
    }
    if (connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        closesocket(s);
        if (error) *error = "connect() failed";
        return false;
    }

    std::ostringstream req;
    req << method << " " << path << " HTTP/1.1\r\n";
    req << "Host: " << host << ":" << port << "\r\n";
    req << "Content-Type: application/json\r\n";
    req << "Content-Length: " << body.size() << "\r\n";
    req << "Connection: close\r\n\r\n";
    req << body;
    const std::string wire = req.str();
    if (!SendAll(s, wire.data(), wire.size())) {
        closesocket(s);
        if (error) *error = "send() failed";
        return false;
    }

    std::string rawHead;
    if (!RecvHttpMessage(s, rawHead, outBody)) {
        closesocket(s);
        if (error) *error = "recv() failed";
        return false;
    }
    closesocket(s);

    outStatus = 0;
    std::istringstream hs(rawHead);
    std::string        httpVer;
    hs >> httpVer >> outStatus;
    return outStatus > 0;
#endif
}

}  // namespace loco
