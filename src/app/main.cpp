// Locomotion Lab - third-person character animation test level, built on Monster Engine.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

#include <GLFW/glfw3.h>

#include "app/GameLayer.h"
#include "engine/Application.h"
#include "engine/core/LoadProfile.h"

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <dbghelp.h>
#pragma comment(lib, "dbghelp.lib")
#undef near
#undef far
// A crash prints where it happened (function, file and line of each frame), as loco_tests does:
// the log says where, not only the exit code.
static LONG WINAPI PrintCrash(EXCEPTION_POINTERS* ep) {
    HANDLE proc = GetCurrentProcess();
    SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS);
    SymInitialize(proc, nullptr, TRUE);
    std::printf("## CRASH 0x%08lx at %p\n", ep->ExceptionRecord->ExceptionCode, ep->ExceptionRecord->ExceptionAddress);
    CONTEXT      ctx = *ep->ContextRecord;
    STACKFRAME64 f{};
    f.AddrPC.Offset = ctx.Rip, f.AddrPC.Mode = AddrModeFlat;
    f.AddrFrame.Offset = ctx.Rbp, f.AddrFrame.Mode = AddrModeFlat;
    f.AddrStack.Offset = ctx.Rsp, f.AddrStack.Mode = AddrModeFlat;
    for (int i = 0; i < 24 && StackWalk64(IMAGE_FILE_MACHINE_AMD64, proc, GetCurrentThread(), &f, &ctx, nullptr, SymFunctionTableAccess64, SymGetModuleBase64, nullptr); ++i) {
        char         buf[sizeof(SYMBOL_INFO) + 256] = {};
        SYMBOL_INFO* sym = reinterpret_cast<SYMBOL_INFO*>(buf);
        sym->SizeOfStruct = sizeof(SYMBOL_INFO), sym->MaxNameLen = 255;
        DWORD64         off  = 0;
        DWORD           loff = 0;
        IMAGEHLP_LINE64 line{};
        line.SizeOfStruct = sizeof line;
        const bool named  = SymFromAddr(proc, f.AddrPC.Offset, &off, sym);
        const bool lined  = SymGetLineFromAddr64(proc, f.AddrPC.Offset, &loff, &line);
        std::printf("##   %2d %s  %s:%lu\n", i, named ? sym->Name : "?", lined ? line.FileName : "?", lined ? line.LineNumber : 0UL);
    }
    std::fflush(stdout);
    return EXCEPTION_EXECUTE_HANDLER;
}
#endif

namespace {
std::string Env(const char* name) {
    char*       value = nullptr;
    size_t      len   = 0;
    std::string out   = _dupenv_s(&value, &len, name) == 0 && value ? value : "";
    std::free(value);
    return out;
}
}  // namespace

int main() {
#ifdef _WIN32
    SetUnhandledExceptionFilter(PrintCrash);
    // A copy taken to another computer (scripts/pack_test.ps1) keeps the game's files in dados\
    // beside the exe. Everything is then found from the exe's own folder, whatever folder it was
    // started from: the engine's assets\ and cache\ there, the game's in dados\assets and dados\nature.
    {
        namespace fs = std::filesystem;
        wchar_t     exe[MAX_PATH];
        const DWORD n = GetModuleFileNameW(nullptr, exe, MAX_PATH);
        std::error_code ec;
        const fs::path  dir = n > 0 && n < MAX_PATH ? fs::path(exe).parent_path() : fs::path();
        if (!dir.empty() && fs::is_directory(dir / "dados" / "assets", ec)) {
            fs::current_path(dir, ec);
            if (Env("LOCO_ASSETS_DIR").empty()) _wputenv_s(L"LOCO_ASSETS_DIR", (dir / "dados" / "assets").c_str());
            if (Env("LOCO_NATURE_DIR").empty() && fs::is_directory(dir / "dados" / "nature", ec))
                _wputenv_s(L"LOCO_NATURE_DIR", (dir / "dados" / "nature").c_str());
        }
    }
#endif
    const auto                   started = std::chrono::steady_clock::now();
    se::ApplicationSpecification spec;
    spec.Name            = "Locomotion Lab";
    spec.WindowWidth     = 1600;
    spec.WindowHeight    = 900;
    spec.WindowDecorated = true;
    spec.StartMaximized  = false;
    spec.EnableImGui     = true;
    // LOCO_VSYNC=0 uncaps the frame rate (performance measurements).
    spec.VSync = Env("LOCO_VSYNC") != "0";

    // A run started by a script (tour, recording, captures, a timed run) keeps out of the way of
    // whoever is at the main monitor: it opens on another one (LOCO_MONITOR=n picks it, counted
    // from 1 as GLFW lists them, the primary first; by default the first that is not the primary),
    // hidden until it is there and without taking the keyboard.
    const bool scripted = !Env("LOCO_DEMO").empty() || !Env("LOCO_RECORD").empty() || !Env("LOCO_CAPTURE").empty() || !Env("LOCO_QUIT_AT").empty();
    if (scripted && glfwInit()) {  // the engine's own glfwInit later does nothing more; these hints stay
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        glfwWindowHint(GLFW_FOCUSED, GLFW_FALSE);
        glfwWindowHint(GLFW_FOCUS_ON_SHOW, GLFW_FALSE);
    }

    se::Application app(spec);
    // LOCO_MONITOR=n also places a window opened by hand (the map editor's Play asks for monitor 2).
    if (scripted || !Env("LOCO_MONITOR").empty()) {
        auto*         window   = static_cast<GLFWwindow*>(app.GetWindow().GetNativeWindow());
        int           count    = 0;
        GLFWmonitor** monitors = glfwGetMonitors(&count);
        const int     asked    = std::atoi(Env("LOCO_MONITOR").c_str());
        const int     pick     = asked >= 1 ? asked - 1 : (count > 1 ? 1 : 0);
        if (window && monitors && pick < count) {
            int x = 0, y = 0, w = 0, h = 0, ww = 0, wh = 0;
            glfwGetMonitorWorkarea(monitors[pick], &x, &y, &w, &h);
            glfwGetWindowSize(window, &ww, &wh);
            glfwSetWindowPos(window, x + std::max(0, (w - ww) / 2), y + std::max(30, (h - wh) / 2));
            std::printf("## window on monitor %d of %d (work area %d,%d %dx%d)\n", pick + 1, count, x, y, w, h);
        }
        if (window) glfwShowWindow(window);
    }
    se::LoadProfile::Add("engine: window and renderer", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
    app.PushLayer<loco::GameLayer>();
    const int code = app.Run();
    std::printf("## exit: program ends at %.2f s%c", std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count(), 10);
    std::fflush(stdout);
    return code;
}
