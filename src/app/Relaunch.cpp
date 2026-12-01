// Starting the game again in another level.
//
// A level is made once, when the game starts (the simulation, the baked light, every mesh of the
// place): going from one to another is the game started again with the other one asked for, in a
// process of its own, and this one closed. (Kept in a file of its own: the system's header is not
// one to have in the same file as the game's.)
#include "app/Relaunch.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <cstdlib>
#endif

namespace loco {

bool RelaunchInLevel(const std::string& level) {
#ifdef _WIN32
    // (The new process is given this one's environment, with the level changed in it.)
    if (_putenv_s("LOCO_LEVEL", level.c_str()) != 0) return false;
    wchar_t path[MAX_PATH];
    if (GetModuleFileNameW(nullptr, path, MAX_PATH) == 0) return false;
    std::wstring        line = GetCommandLineW();
    STARTUPINFOW        start{};
    PROCESS_INFORMATION made{};
    start.cb = sizeof(start);
    if (!CreateProcessW(path, line.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr, &start, &made)) return false;
    CloseHandle(made.hThread);
    CloseHandle(made.hProcess);
    return true;
#else
    (void)level;
    return false;
#endif
}

}  // namespace loco
