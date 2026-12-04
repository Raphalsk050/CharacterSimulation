#include "app/ProcessMemory.h"

#include <glad/glad.h>

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>
#include <dxgi1_4.h>
#pragma comment(lib, "dxgi.lib")
#endif

namespace loco {

MemoryNow ProcessMemory() {
    MemoryNow m;
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    pmc.cb = sizeof pmc;
    if (K32GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&pmc), sizeof pmc)) {
        m.workingSet   = pmc.WorkingSetSize;
        m.privateBytes = pmc.PrivateUsage;
    }
    // This process's use of the card's own memory, as Windows keeps it (whatever the API): the
    // adapter with the most memory of its own.
    IDXGIFactory4* factory = nullptr;
    if (SUCCEEDED(CreateDXGIFactory1(__uuidof(IDXGIFactory4), reinterpret_cast<void**>(&factory)))) {
        size_t        most = 0;
        IDXGIAdapter1* adapter = nullptr;
        for (UINT i = 0; factory->EnumAdapters1(i, &adapter) != DXGI_ERROR_NOT_FOUND; ++i) {
            DXGI_ADAPTER_DESC1 desc{};
            adapter->GetDesc1(&desc);
            IDXGIAdapter3* a3 = nullptr;
            if (desc.DedicatedVideoMemory > most && SUCCEEDED(adapter->QueryInterface(__uuidof(IDXGIAdapter3), reinterpret_cast<void**>(&a3)))) {
                DXGI_QUERY_VIDEO_MEMORY_INFO info{};
                if (SUCCEEDED(a3->QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_LOCAL, &info))) most = desc.DedicatedVideoMemory, m.gpuOwn = info.CurrentUsage;
                a3->Release();
            }
            adapter->Release();
        }
        factory->Release();
    }
#endif
    // NVIDIA's GL_NVX_gpu_memory_info: the dedicated memory and what is left of it, in KB.
    GLint total = 0, avail = 0;
    while (glGetError() != GL_NO_ERROR) {
    }
    glGetIntegerv(0x9048, &total);
    glGetIntegerv(0x9049, &avail);
    if (glGetError() == GL_NO_ERROR && total > 0) {
        m.gpuTotal = static_cast<size_t>(total) * 1024u;
        m.gpuFree  = static_cast<size_t>(avail) * 1024u;
    }
    return m;
}

}  // namespace loco
