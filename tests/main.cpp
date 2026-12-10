// loco_tests - headless checks. Every check prints numbers; nothing here opens a window.
//   loco_tests inspect <model> [animation file or folder]   skeleton + clip statistics
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>

#include "anim/ClipImporter.h"
#include "anim/Skeleton.h"
#include "engine/animation/SkinnedModelLoader.h"
#include "world/Level.h"
#include "world/SceneFormat.h"

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <dbghelp.h>
#pragma comment(lib, "dbghelp.lib")
#undef near
#undef far
// The frames of a thread's stack (function, file and line), written into `out` (no allocation of
// our own: the thread may be stopped holding the heap).
static void WalkStack(HANDLE thread, CONTEXT ctx, char* out, size_t room) {
    HANDLE       proc = GetCurrentProcess();
    STACKFRAME64 f{};
    f.AddrPC.Offset = ctx.Rip, f.AddrPC.Mode = AddrModeFlat;
    f.AddrFrame.Offset = ctx.Rbp, f.AddrFrame.Mode = AddrModeFlat;
    f.AddrStack.Offset = ctx.Rsp, f.AddrStack.Mode = AddrModeFlat;
    size_t used = 0;
    for (int i = 0; i < 24 && StackWalk64(IMAGE_FILE_MACHINE_AMD64, proc, thread, &f, &ctx, nullptr, SymFunctionTableAccess64, SymGetModuleBase64, nullptr); ++i) {
        char         buf[sizeof(SYMBOL_INFO) + 256] = {};
        SYMBOL_INFO* sym = reinterpret_cast<SYMBOL_INFO*>(buf);
        sym->SizeOfStruct = sizeof(SYMBOL_INFO), sym->MaxNameLen = 255;
        DWORD64         off  = 0;
        DWORD           loff = 0;
        IMAGEHLP_LINE64 line{};
        line.SizeOfStruct = sizeof line;
        const bool named  = SymFromAddr(proc, f.AddrPC.Offset, &off, sym);
        const bool lined  = SymGetLineFromAddr64(proc, f.AddrPC.Offset, &loff, &line);
        const int  n      = std::snprintf(out + used, room - used, "##   %2d %s  %s:%lu\n", i, named ? sym->Name : "?", lined ? line.FileName : "?",
                                          lined ? line.LineNumber : 0UL);
        if (n <= 0 || used + static_cast<size_t>(n) >= room) break;
        used += static_cast<size_t>(n);
    }
}

// A crash prints where it happened, as text: a check that brings the program down says so in the
// log, not only with an exit code.
static LONG WINAPI PrintCrash(EXCEPTION_POINTERS* ep) {
    SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS);
    SymInitialize(GetCurrentProcess(), nullptr, TRUE);
    std::printf("## CRASH 0x%08lx at %p\n", ep->ExceptionRecord->ExceptionCode, ep->ExceptionRecord->ExceptionAddress);
    static char frames[16384];
    frames[0] = 0;
    WalkStack(GetCurrentThread(), *ep->ContextRecord, frames, sizeof frames);
    std::fputs(frames, stdout);
    std::fflush(stdout);
    return EXCEPTION_EXECUTE_HANDLER;
}

// A scenario that never ends (a loop that does not stop) would hold a processor for hours with
// nothing more in the log. Past LOCO_TEST_LIMIT seconds in one scenario (900 unless set; 0: no
// limit) the run stops, saying which scenario and where the main thread was.
static std::atomic<long long>   gScenarioSince{0};
static std::atomic<const char*> gScenarioName{nullptr};
void ScenarioStarted(const char* name) {
    gScenarioName  = name;
    gScenarioSince = std::chrono::steady_clock::now().time_since_epoch().count();
}

static void StartWatchdog() {
    const char*  set   = std::getenv("LOCO_TEST_LIMIT");
    const double limit = set && *set ? std::atof(set) : 900.0;
    if (limit <= 0.0) return;
    HANDLE main = nullptr;
    if (!DuplicateHandle(GetCurrentProcess(), GetCurrentThread(), GetCurrentProcess(), &main, 0, FALSE, DUPLICATE_SAME_ACCESS)) return;
    std::thread([main, limit] {
        for (;;) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            const long long since = gScenarioSince;
            if (since == 0) continue;
            const auto   now = std::chrono::steady_clock::now().time_since_epoch();
            const double ran = std::chrono::duration<double>(now - std::chrono::steady_clock::duration(since)).count();
            if (ran < limit) continue;
            const char* name = gScenarioName.load();
            std::printf("## FAIL %s still running after %.0f s (LOCO_TEST_LIMIT %.0f): stopped. The main thread was in:\n", name ? name : "?", ran, limit);
            std::fflush(stdout);
            // If reading the stack sticks (the main thread stopped holding a lock it needs), the
            // process ends anyway.
            std::thread([] {
                std::this_thread::sleep_for(std::chrono::seconds(20));
                TerminateProcess(GetCurrentProcess(), 3);
            }).detach();
            SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME);
            SymInitialize(GetCurrentProcess(), nullptr, TRUE);
            static char frames[16384];
            frames[0] = 0;
            if (SuspendThread(main) != static_cast<DWORD>(-1)) {
                alignas(16) CONTEXT ctx{};
                ctx.ContextFlags = CONTEXT_FULL;
                if (GetThreadContext(main, &ctx)) WalkStack(main, ctx, frames, sizeof frames);
                ResumeThread(main);
            }
            std::fputs(frames, stdout);
            std::fflush(stdout);
            TerminateProcess(GetCurrentProcess(), 3);
        }
    }).detach();
}
#else
void ScenarioStarted(const char*) {}
static void StartWatchdog() {}
#endif

using namespace loco;

static void PrintClip(const Clip& c, const ClipImportReport& rep, const Skeleton& sk) {
    int cl = 0, cr = 0;
    for (auto v : c.contact[kLeft]) cl += v;
    for (auto v : c.contact[kRight]) cr += v;
    const auto& end = c.motion.back();
    std::printf("## %-34s %5.2f %4d %5.2f %6.2f %6.2f %6.1f %6.2f %5.2f %5.3f %5.2f | L%3.0f%% R%3.0f%% | end (%.2f,%.2f) %5.0fdeg | %d/%d\n",
                c.name.c_str(), c.duration, c.inPlace ? 1 : 0, c.speed, c.velocity.x, c.velocity.z, Degrees(c.turnRate), c.strideTime,
                c.phaseOffset, c.maxFootSlide, rep.hipHeightRatio, 100.0f * cl / c.frames, 100.0f * cr / c.frames, end.pos.x, end.pos.z,
                Degrees(end.yaw), rep.matchedBones, sk.Count());
}

static int Inspect(const std::string& modelPath, const std::string& animPath, bool loop) {
    auto data = se::SkinnedModelLoader::Load(modelPath);
    if (!data) {
        std::puts("## FAIL could not load model");
        return 1;
    }
    Skeleton sk;
    if (!sk.Build(*data, 0.0f)) {
        std::puts("## FAIL skeleton build");
        return 1;
    }
    const auto& m = sk.Map();
    std::printf("## skeleton bones=%d root=%s height=%.3f hip=%.3f unit=%.5f bindScale=%.5f leg=%.3f ankle=%.3f spine=%zu neck=%zu\n",
                sk.Count(), sk[sk.Root()].name.c_str(), sk.Height(), sk.HipHeight(), sk.UnitScale(), sk.BindScale(), sk.LegLength(kLeft),
                sk.AnkleHeight(kLeft), m.spineChain.size(), m.neckChain.size());
    auto p = [&](const char* label, int b) {
        if (b < 0) return;
        const auto& g = sk[b].bindGlobal.pos;
        std::printf("##   %-8s %-24s (%.3f, %.3f, %.3f)\n", label, sk[b].name.c_str(), g.x, g.y, g.z);
    };
    p("hips", m.hips);
    p("chest", m.chest);
    p("head", m.head);
    p("handL", m.hand[kLeft]);
    p("footL", m.foot[kLeft]);
    p("toeL", m.toe[kLeft]);
    if (animPath.empty()) return 0;

    std::printf("## %-34s %5s %4s %5s %6s %6s %6s %6s %5s %5s %5s\n", "clip", "dur", "inpl", "speed", "velX", "velZ", "turn/s", "stride",
                "phase", "slide", "hipR");
    std::vector<std::string> files;
    if (std::filesystem::is_directory(animPath)) {
        for (auto& e : std::filesystem::directory_iterator(animPath)) files.push_back(e.path().string());
    } else {
        files.push_back(animPath);
    }
    for (const auto& f : files) {
        std::string err;
        auto        file = AnimFile::Open(f, &err);
        if (!file) {
            std::printf("## FAIL open %s: %s\n", f.c_str(), err.c_str());
            continue;
        }
        {
            // Where the file's own nodes stand at rest (scene space, the file's units and axes).
            std::printf("## rest %s:", std::filesystem::path(f).filename().string().c_str());
            for (int b : {sk.Root(), m.hips, m.head, m.foot[kLeft], m.foot[kRight], m.thigh[kLeft]}) {
                glm::mat4 g;
                if (b >= 0 && file->NodeGlobalBind(sk[b].name, g)) std::printf(" %s (%.3f, %.3f, %.3f)", sk[b].name.c_str(), g[3].x, g[3].y, g[3].z);
            }
            std::printf("\n");
            {
                // The root bone's rest axes in the file's scene, and the map from the model's scene
                // to character space: files that stand on another up axis show it here.
                glm::mat4 g;
                if (file->NodeGlobalBind(sk[sk.Root()].name, g)) {
                    const glm::mat4& X = sk.SourceToChar();
                    std::printf("## root axes x(%.2f %.2f %.2f) y(%.2f %.2f %.2f) z(%.2f %.2f %.2f) | model scene->char x(%.2f %.2f %.2f) y(%.2f %.2f %.2f) z(%.2f %.2f %.2f)\n",
                                g[0].x, g[0].y, g[0].z, g[1].x, g[1].y, g[1].z, g[2].x, g[2].y, g[2].z, X[0].x, X[0].y, X[0].z, X[1].x,
                                X[1].y, X[1].z, X[2].x, X[2].y, X[2].z);
                }
            }
            // Same rig family: how far each bone's rest frame (relative to its parent) is from ours.
            // Local rotations copy over only where these agree; the bone axis (towards the child)
            // says whether the frames match even when the rest poses differ (A-pose, T-pose).
            float worst = 0.0f, sum = 0.0f;
            int   n = 0, worstBone = -1;
            for (int b = 0; b < sk.Count(); ++b) {
                int pa = sk[b].parent;
                if (pa < 0 || sk[pa].parent < 0) continue;
                glm::mat4 gb, gp;
                if (!file->NodeGlobalBind(sk[b].name, gb) || !file->NodeGlobalBind(sk[pa].name, gp)) continue;
                glm::vec3 lp = glm::vec3(glm::inverse(gp) * gb[3]);
                glm::vec3 tp = sk[b].bindLocal.pos;
                if (glm::length(lp) < 1e-4f || glm::length(tp) < 1e-4f) continue;
                float a = Degrees(std::acos(std::clamp(glm::dot(glm::normalize(lp), glm::normalize(tp)), -1.0f, 1.0f)));
                sum += a;
                ++n;
                if (a > worst) worst = a, worstBone = b;
                if (a > 3.0f && std::getenv("LOCO_INSPECT_BONES")) std::printf("##   axis %-24s %.1f deg\n", sk[b].name.c_str(), a);
            }
            if (n > 0)
                std::printf("## bone axes vs ours: mean %.1f deg, worst %.1f deg (%s), %d bones\n", sum / n, worst,
                            worstBone >= 0 ? sk[worstBone].name.c_str() : "-", n);
        }
        for (const auto& take : file->Takes()) {
            ClipImportSettings s;
            s.loop = loop;
            ClipImportReport rep;
            auto             c = file->Import(file->Takes().size() > 1 ? take.name : "", sk, s, &rep);
            if (!c) {
                std::printf("## %-34s FAIL %s\n", take.name.c_str(), rep.error.c_str());
                continue;
            }
            PrintClip(*c, rep, sk);
            if (std::getenv("LOCO_INSPECT_FACE")) {
                // Which way the chest faces (from the line of the shoulders) against the way the
                // root moves, both in degrees towards the character's left (+X) from straight
                // ahead (+Z): strafing clips named by another convention are read by this.
                Pose               pose;
                std::vector<Xform> g;
                const auto&        mm = sk.Map();
                glm::vec3          fwd(0.0f), hipFwd(0.0f);
                for (int i = 0; i < 16; ++i) {  // over the whole clip: the clavicles and the thighs
                    c->Sample(c->duration * (static_cast<float>(i) + 0.5f) / 16.0f, pose, sk);
                    ComputeGlobals(sk, pose, g);
                    // (A sampled pose stands in the clip's moving frame at that time.)
                    fwd += glm::cross(g[mm.clavicle[kLeft]].pos - g[mm.clavicle[kRight]].pos, glm::vec3(0.0f, 1.0f, 0.0f));
                    hipFwd += glm::cross(g[mm.thigh[kLeft]].pos - g[mm.thigh[kRight]].pos, glm::vec3(0.0f, 1.0f, 0.0f));
                }
                const Xform d    = c->RootDelta(0.0f, c->duration);
                const float face = Degrees(std::atan2(fwd.x, fwd.z));
                std::printf("## hips %-30s %6.0f\n", c->name.c_str(), Degrees(std::atan2(hipFwd.x, hipFwd.z)));
                // A clip kept in place moves by its feet: the way they push (the clip's velocity).
                const glm::vec3 v    = glm::length(glm::vec2(d.pos.x, d.pos.z)) > 0.05f ? d.pos : c->velocity;
                const float     move = glm::length(glm::vec2(v.x, v.z)) > 0.05f ? Degrees(std::atan2(v.x, v.z)) : 0.0f;
                float           rel  = move - face;
                while (rel > 180.0f) rel -= 360.0f;
                while (rel < -180.0f) rel += 360.0f;
                std::printf("## face %-30s chest %6.0f  moves %6.0f  moves vs chest %6.0f\n", c->name.c_str(), face, move, rel);
            }
            if (file->Takes().size() == 1) break;
        }
    }
    return 0;
}

int RunScenarios(const std::string& filter);
int RunProbe(int argc, char** argv);
int VehicleProbe(int argc, char** argv);
int RunAudit(int argc, char** argv);
int RunClipAudit(int argc, char** argv);
int RunSeatFit(int argc, char** argv);
int RunBodyProbe(int argc, char** argv);
int RunMannequin(int argc, char** argv);
int RunBalanceAudit(int argc, char** argv);
int RunLoopCheck(int argc, char** argv);
int RunTraversalCheck(int argc, char** argv);
int RunLightTool(int argc, char** argv);
int RunGiTool(int argc, char** argv);
int RunTorchReference(int argc, char** argv);
int RunClusterTool(int argc, char** argv);
int RunExitTrace(int argc, char** argv);
int RunPerfSweep(int argc, char** argv);
int RunWeaponTools(int argc, char** argv);
int RunIslandsPerf(int argc, char** argv);
int RunTextureCheck(int argc, char** argv);
int RunAutoClusterCheck(int argc, char** argv);

int        RunServeScene(int argc, char** argv);
static int RunDumpLevel(int argc, char** argv) {
    if (argc < 4) {
        std::puts("usage: loco_tests dump-level <animation|city|police|range|water|forest|vehicle|flat> <out.json>");
        return 1;
    }
    const std::string kind = argv[2];
    const std::string out  = argv[3];
    Level             lvl  = kind == "city" ? BuildCityLevel() : kind == "police" ? BuildPoliceLevel() : kind == "range" ? BuildRangeLevel() : kind == "water" ? BuildWaterLevel() : kind == "forest" ? BuildForestLevel() : kind == "vehicle" ? BuildVehicleTestLevel() : kind == "flat" ? BuildFlatLevel() : BuildAnimationTestLevel();
    auto              sc   = std::make_shared<LevelScene>();
    sc->name               = kind == "animation" ? "test_level" : kind;
    sc->boxGuids.reserve(lvl.boxes.size());
    for (size_t i = 0; i < lvl.boxes.size(); ++i) sc->boxGuids.push_back("box_" + std::to_string(i));
    sc->lightGuids.reserve(lvl.lights.size());
    for (size_t i = 0; i < lvl.lights.size(); ++i) sc->lightGuids.push_back("light_" + std::to_string(i));
    lvl.scene = std::move(sc);
    std::string err;
    if (!SaveSceneToFile(out, lvl, &err)) {
        std::printf("## FAIL dump-level: %s\n", err.c_str());
        return 1;
    }
    std::printf("## DUMP LEVEL OK: %s -> %s (boxes=%zu lights=%zu zones=%zu portals=%zu fixtures=%zu decals=%zu panels=%zu props=%zu npcs=%zu cars=%zu clouds=%zu plants=%zu markers=%zu labels=%zu)\n",
                kind.c_str(), out.c_str(), lvl.boxes.size(), lvl.lights.size(), lvl.zones.size(), lvl.portals.size(),
                lvl.fixtures.size(), lvl.decals.size(), lvl.panels.size(), lvl.props.size(), lvl.npcs.size(),
                lvl.cars.size(), lvl.clouds.size(), lvl.plants.size(), lvl.markers.size(), lvl.labels.size());
    return 0;
}

int main(int argc, char** argv) {
#ifdef _WIN32
    SetUnhandledExceptionFilter(PrintCrash);
#endif
    if (argc > 1 && std::strcmp(argv[1], "dump-level") == 0) return RunDumpLevel(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "serve-scene") == 0) return RunServeScene(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "weapons") == 0) return RunWeaponTools(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "perf") == 0) return RunPerfSweep(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "islands_perf") == 0) return RunIslandsPerf(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "textures") == 0) return RunTextureCheck(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "autoclusters") == 0) return RunAutoClusterCheck(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "mannequin") == 0) return RunMannequin(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "balance") == 0) return RunBalanceAudit(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "loops") == 0) return RunLoopCheck(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "traverse") == 0) return RunTraversalCheck(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "light") == 0) return RunLightTool(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "gi") == 0) return RunGiTool(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "reference") == 0) return RunTorchReference(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "clusters") == 0) return RunClusterTool(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "exits") == 0) return RunExitTrace(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "probe") == 0) return RunProbe(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "car") == 0) return VehicleProbe(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "audit") == 0) return RunAudit(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "clips") == 0) return RunClipAudit(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "seat") == 0) return RunSeatFit(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "body") == 0) return RunBodyProbe(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "run") == 0) {
        StartWatchdog();
        return RunScenarios(argc > 2 ? argv[2] : "");
    }
    if (argc > 2 && std::strcmp(argv[1], "inspect") == 0) {
        bool loop = !(argc > 4 && std::strcmp(argv[4], "noloop") == 0);
        return Inspect(argv[2], argc > 3 ? argv[3] : "", loop);
    }
    std::puts("usage: loco_tests run [filter] | perf [marker filter] | islands_perf [km] | audit [filter] [-top N] [-ascii N] [-at s] [-npc] | clips [filter] [-v] [-pose slot s] | seat [model] [-seat N] | body [-joint name] [-stand s] | inspect <model> [animation file or folder] [noloop]");
    return 0;
}
