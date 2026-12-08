// Compiles a CUDA file to PTX with NVRTC and writes the PTX as a C++ header (a char array), for the
// lightmap bake's OptiX programs (src/world/gpu/bake_optix.cu). Run by the build only:
//   ptx_embed <nvrtc64_*.dll> <nvrtc-builtins64_*.dll> <file.cu> <out.h> <array name> [-I dir]...
// NVRTC is loaded from where the build found it: nothing of it goes into the game.
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {
using CreateFn  = int (*)(void**, const char*, const char*, int, const char* const*, const char* const*);
using CompileFn = int (*)(void*, int, const char* const*);
using SizeFn    = int (*)(void*, size_t*);
using GetFn     = int (*)(void*, char*);
}  // namespace

int main(int argc, char** argv) {
    if (argc < 6) {
        std::fprintf(stderr, "usage: ptx_embed <nvrtc dll> <nvrtc builtins dll> <file.cu> <out.h> <array name> [-I dir]...\n");
        return 1;
    }
    // The builtins first, from their own folder: nvrtc64 looks for them beside the program otherwise.
    if (!LoadLibraryA(argv[2])) {
        std::fprintf(stderr, "ptx_embed: cannot load %s\n", argv[2]);
        return 1;
    }
    HMODULE rtc = LoadLibraryA(argv[1]);
    if (!rtc) {
        std::fprintf(stderr, "ptx_embed: cannot load %s\n", argv[1]);
        return 1;
    }
    const auto create   = reinterpret_cast<CreateFn>(reinterpret_cast<void*>(GetProcAddress(rtc, "nvrtcCreateProgram")));
    const auto compile  = reinterpret_cast<CompileFn>(reinterpret_cast<void*>(GetProcAddress(rtc, "nvrtcCompileProgram")));
    const auto logSize  = reinterpret_cast<SizeFn>(reinterpret_cast<void*>(GetProcAddress(rtc, "nvrtcGetProgramLogSize")));
    const auto logGet   = reinterpret_cast<GetFn>(reinterpret_cast<void*>(GetProcAddress(rtc, "nvrtcGetProgramLog")));
    const auto codeSize = reinterpret_cast<SizeFn>(reinterpret_cast<void*>(GetProcAddress(rtc, "nvrtcGetPTXSize")));
    const auto codeGet  = reinterpret_cast<GetFn>(reinterpret_cast<void*>(GetProcAddress(rtc, "nvrtcGetPTX")));
    if (!create || !compile || !logSize || !logGet || !codeSize || !codeGet) {
        std::fprintf(stderr, "ptx_embed: %s is not NVRTC\n", argv[1]);
        return 1;
    }
    std::ifstream in(argv[3], std::ios::binary);
    if (!in) {
        std::fprintf(stderr, "ptx_embed: cannot read %s\n", argv[3]);
        return 1;
    }
    std::stringstream source;
    source << in.rdbuf();
    const std::string text = source.str();

    // As the OptiX SDK compiles its programs with NVRTC: relocatable, device by default.
    std::vector<std::string> options = {"--gpu-architecture=compute_75", "-std=c++17", "-rdc=true", "-default-device", "-D__x86_64", "--use_fast_math"};
    for (int i = 6; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "-I") == 0) options.push_back(std::string("--include-path=") + argv[++i]);
    }
    std::vector<const char*> raw;
    for (const std::string& o : options) raw.push_back(o.c_str());
    void* prog = nullptr;
    if (create(&prog, text.c_str(), argv[3], 0, nullptr, nullptr) != 0) {
        std::fprintf(stderr, "ptx_embed: nvrtcCreateProgram failed\n");
        return 1;
    }
    const int result = compile(prog, static_cast<int>(raw.size()), raw.data());
    size_t    ls     = 0;
    logSize(prog, &ls);
    std::string log(ls, '\0');
    if (ls > 0) logGet(prog, log.data());
    if (result != 0) {
        std::fprintf(stderr, "ptx_embed: %s does not compile (%d):\n%s\n", argv[3], result, log.c_str());
        return 1;
    }
    if (log.size() > 1) std::printf("%s\n", log.c_str());
    size_t ps = 0;
    codeSize(prog, &ps);
    std::string ptx(ps, '\0');
    codeGet(prog, ptx.data());

    std::ostringstream out;
    out << "// Made by tools/ptx_embed from " << argv[3] << " (the PTX NVRTC compiled it to). Do not edit.\n";
    out << "static const char " << argv[5] << "[] = {\n";
    for (size_t i = 0; i < ptx.size(); ++i) {
        out << static_cast<int>(static_cast<unsigned char>(ptx[i])) << (i + 1 < ptx.size() ? "," : "");
        if (i % 32 == 31) out << '\n';
    }
    out << "};\n";
    std::ofstream file(argv[4], std::ios::binary);
    file << out.str();
    if (!file) {
        std::fprintf(stderr, "ptx_embed: cannot write %s\n", argv[4]);
        return 1;
    }
    std::printf("ptx_embed: %s, %zu bytes of PTX\n", argv[4], ptx.size());
    return 0;
}
