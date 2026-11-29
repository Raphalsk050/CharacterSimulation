// Locomotion Lab - third-person character animation test level, built on Monster Engine.
#include <cstdlib>
#include <string>

#include "app/GameLayer.h"
#include "engine/Application.h"

int main() {
    se::ApplicationSpecification spec;
    spec.Name            = "Locomotion Lab";
    spec.WindowWidth     = 1600;
    spec.WindowHeight    = 900;
    spec.WindowDecorated = true;
    spec.StartMaximized  = false;
    spec.EnableImGui     = true;
    // LOCO_VSYNC=0 uncaps the frame rate (performance measurements).
    char*  value = nullptr;
    size_t len   = 0;
    spec.VSync   = !(_dupenv_s(&value, &len, "LOCO_VSYNC") == 0 && value && std::string(value) == "0");
    std::free(value);

    se::Application app(spec);
    app.PushLayer<loco::GameLayer>();
    return app.Run();
}
