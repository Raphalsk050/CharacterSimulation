// Locomotion Lab - third-person character animation test level, built on Monster Engine.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>

#include <GLFW/glfw3.h>

#include "app/GameLayer.h"
#include "engine/Application.h"
#include "engine/core/LoadProfile.h"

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
