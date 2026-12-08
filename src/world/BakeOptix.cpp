// The lightmap bake's texels through OptiX (BakeGpu.h): the work of the Vulkan shader
// (gpu/bake_common.h, here in gpu/bake_optix.cu, compiled to PTX when the game is built), its rays
// through the ray tracing cores. nvcuda.dll and the driver's OptiX are loaded here, so a computer
// without them bakes with Vulkan or on the processor.
#include "world/BakeGpu.h"

#if LOCO_BAKE_OPTIX
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

// The CUDA driver's types OptiX names (cuda.h is not needed: its functions are loaded below).
typedef struct CUctx_st*    CUcontext;
typedef struct CUstream_st* CUstream;
#define OPTIX_DONT_INCLUDE_CUDA
#include <optix.h>
#include <optix_function_table_definition.h>
#include <optix_stack_size.h>
#include <optix_stubs.h>
#pragma comment(lib, "Cfgmgr32.lib")  // (optixInit finds the driver's OptiX through it)

#include <algorithm>
#include <cstring>
#include <type_traits>

namespace loco {
namespace {

#include "bake_optix_ptx.h"

// As bake_optix.cu's BakeLaunch: the numbers, the scene, one pointer a buffer.
struct BakeLaunch {
    gpu::GParams           params;
    OptixTraversableHandle scene;
    CUdeviceptr            buffers[11];  // boxes ... triBox, then the texels
};
constexpr int kData = 10, kFaces = 6;  // the scene's buffers; the faces' among them

struct alignas(OPTIX_SBT_RECORD_ALIGNMENT) Record {
    char header[OPTIX_SBT_RECORD_HEADER_SIZE];
};

class OptixBaker final : public GpuBaker {
   public:
    ~OptixBaker() override { Drop(); }
    const char* Name() const override { return name_.c_str(); }
    bool        Start(std::string& why);
    bool        Load(const GpuBakeScene& scene, std::string& why) override;
    bool        Faces(const std::vector<gpu::GFace>& faces, std::string& why) override;
    bool        Run(int first, int count, gpu::GTexel* out, std::string& why) override;

   private:
    bool Cu(int r, const char* what, std::string& why) {
        if (r == 0) return true;
        why = std::string(what) + " failed (CUDA " + std::to_string(r) + ")";
        return false;
    }
    bool Ox(OptixResult r, const char* what, std::string& why) {
        if (r == OPTIX_SUCCESS) return true;
        why = std::string(what) + " failed (" + optixGetErrorName(r) + ")";
        if (logSize_ > 1) why += ": " + std::string(log_, std::min(logSize_, sizeof(log_)) - 1);
        return false;
    }
    bool Alloc(CUdeviceptr& p, size_t bytes, std::string& why) { return Cu(memAlloc_(&p, std::max<size_t>(bytes, 16)), "cuMemAlloc", why); }
    bool Upload(CUdeviceptr& p, const void* data, size_t bytes, std::string& why) {
        if (!Alloc(p, bytes, why)) return false;
        return bytes == 0 || Cu(memcpyHtoD_(p, data, bytes), "cuMemcpyHtoD", why);
    }
    void Free(CUdeviceptr& p) {
        if (p) memFree_(p);
        p = 0;
    }
    bool Build(const OptixBuildInput& input, CUdeviceptr& store, OptixTraversableHandle& handle, std::string& why);
    void Drop();

    HMODULE lib_ = nullptr;
    int (*init_)(unsigned)                            = nullptr;
    int (*deviceGet_)(int*, int)                      = nullptr;
    int (*deviceName_)(char*, int, int)               = nullptr;
    int (*retain_)(CUcontext*, int)                   = nullptr;
    int (*release_)(int)                              = nullptr;
    int (*setCurrent_)(CUcontext)                     = nullptr;
    int (*synchronize_)()                             = nullptr;
    int (*memAlloc_)(CUdeviceptr*, size_t)            = nullptr;
    int (*memFree_)(CUdeviceptr)                      = nullptr;
    int (*memcpyHtoD_)(CUdeviceptr, const void*, size_t) = nullptr;
    int (*memcpyDtoH_)(void*, CUdeviceptr, size_t)    = nullptr;

    int                    device_ = 0;
    CUcontext              cuda_   = nullptr;
    OptixDeviceContext     context_ = nullptr;
    OptixModule            module_  = nullptr;
    OptixProgramGroup      groups_[5] = {};
    OptixPipeline          pipeline_ = nullptr;
    OptixShaderBindingTable sbt_{};
    CUdeviceptr            records_ = 0, vertices_ = 0, indices_ = 0, instances_ = 0, gas_[3] = {0, 0, 0}, ias_ = 0, data_[kData] = {}, out_ = 0, launch_ = 0;
    OptixTraversableHandle scene_ = 0;
    BakeLaunch             params_{};
    int                    capacity_ = 0;
    char                   log_[4096] = {};
    size_t                 logSize_   = 0;
    std::string            name_ = "OptiX";
};

bool OptixBaker::Start(std::string& why) {
    lib_ = LoadLibraryA("nvcuda.dll");
    if (!lib_) return why = "no nvcuda.dll", false;
    const auto load = [&](auto& f, const char* name, const char* other = nullptr) {
        FARPROC p = GetProcAddress(lib_, name);
        if (!p && other) p = GetProcAddress(lib_, other);
        f = reinterpret_cast<std::remove_reference_t<decltype(f)>>(reinterpret_cast<void*>(p));
        return p != nullptr;
    };
    if (!load(init_, "cuInit") || !load(deviceGet_, "cuDeviceGet") || !load(deviceName_, "cuDeviceGetName") || !load(retain_, "cuDevicePrimaryCtxRetain") ||
        !load(release_, "cuDevicePrimaryCtxRelease_v2", "cuDevicePrimaryCtxRelease") || !load(setCurrent_, "cuCtxSetCurrent") || !load(synchronize_, "cuCtxSynchronize") ||
        !load(memAlloc_, "cuMemAlloc_v2") || !load(memFree_, "cuMemFree_v2") || !load(memcpyHtoD_, "cuMemcpyHtoD_v2") || !load(memcpyDtoH_, "cuMemcpyDtoH_v2"))
        return why = "nvcuda.dll lacks a function", false;
    if (!Cu(init_(0), "cuInit", why) || !Cu(deviceGet_(&device_, 0), "cuDeviceGet", why)) return false;
    char name[256] = {};
    deviceName_(name, sizeof(name) - 1, device_);
    if (!Cu(retain_(&cuda_, device_), "cuDevicePrimaryCtxRetain", why)) return cuda_ = nullptr, false;
    if (!Cu(setCurrent_(cuda_), "cuCtxSetCurrent", why)) return false;
    if (!Ox(optixInit(), "optixInit", why)) return false;
    OptixDeviceContextOptions options{};
    if (!Ox(optixDeviceContextCreate(cuda_, &options, &context_), "optixDeviceContextCreate", why)) return false;
    name_ = std::string("OptiX on ") + name;

    // The programs, from the PTX built in.
    OptixModuleCompileOptions mco{};
    mco.maxRegisterCount = OPTIX_COMPILE_DEFAULT_MAX_REGISTER_COUNT;
    mco.optLevel         = OPTIX_COMPILE_OPTIMIZATION_DEFAULT;
    mco.debugLevel       = OPTIX_COMPILE_DEBUG_LEVEL_NONE;
    OptixPipelineCompileOptions pco{};
    pco.traversableGraphFlags            = OPTIX_TRAVERSABLE_GRAPH_FLAG_ALLOW_SINGLE_LEVEL_INSTANCING;
    pco.numPayloadValues                 = 2;
    pco.numAttributeValues               = 2;
    pco.exceptionFlags                   = OPTIX_EXCEPTION_FLAG_NONE;
    pco.pipelineLaunchParamsVariableName = "launch";
    pco.usesPrimitiveTypeFlags           = OPTIX_PRIMITIVE_TYPE_FLAGS_TRIANGLE;
    logSize_                             = sizeof(log_);
    if (!Ox(optixModuleCreate(context_, &mco, &pco, kBakePtx, std::strlen(kBakePtx), log_, &logSize_, &module_), "optixModuleCreate", why)) return false;
    OptixProgramGroupDesc d[5]{};
    d[0].kind                         = OPTIX_PROGRAM_GROUP_KIND_RAYGEN;
    d[0].raygen.module                = module_;
    d[0].raygen.entryFunctionName     = "__raygen__bake";
    d[1].kind                         = OPTIX_PROGRAM_GROUP_KIND_MISS;
    d[1].miss.module                  = module_;
    d[1].miss.entryFunctionName       = "__miss__closest";
    d[2].kind                         = OPTIX_PROGRAM_GROUP_KIND_MISS;
    d[2].miss.module                  = module_;
    d[2].miss.entryFunctionName       = "__miss__shadow";
    d[3].kind                         = OPTIX_PROGRAM_GROUP_KIND_HITGROUP;
    d[3].hitgroup.moduleCH            = module_;
    d[3].hitgroup.entryFunctionNameCH = "__closesthit__closest";
    d[3].hitgroup.moduleAH            = module_;
    d[3].hitgroup.entryFunctionNameAH = "__anyhit__porous";
    d[4].kind                         = OPTIX_PROGRAM_GROUP_KIND_HITGROUP;
    d[4].hitgroup.moduleAH            = module_;
    d[4].hitgroup.entryFunctionNameAH = "__anyhit__porous";
    OptixProgramGroupOptions pgo{};
    logSize_ = sizeof(log_);
    if (!Ox(optixProgramGroupCreate(context_, d, 5, &pgo, log_, &logSize_, groups_), "optixProgramGroupCreate", why)) return false;
    OptixPipelineLinkOptions plo{};
    plo.maxTraceDepth = 1;
    logSize_          = sizeof(log_);
    if (!Ox(optixPipelineCreate(context_, &pco, &plo, groups_, 5, log_, &logSize_, &pipeline_), "optixPipelineCreate", why)) return false;
    OptixStackSizes stacks{};
    for (OptixProgramGroup g : groups_) optixUtilAccumulateStackSizes(g, &stacks, pipeline_);
    unsigned fromTraversal = 0, fromState = 0, continuation = 0;
    optixUtilComputeStackSizes(&stacks, 1, 0, 0, &fromTraversal, &fromState, &continuation);
    if (!Ox(optixPipelineSetStackSize(pipeline_, fromTraversal, fromState, continuation, 2), "optixPipelineSetStackSize", why)) return false;

    // Records: the launch, the two misses, the two hit groups (one a kind of ray; every instance
    // shares them: its offset 0, the ray's kind picks).
    Record records[5];
    for (int i = 0; i < 5; ++i) optixSbtRecordPackHeader(groups_[i], &records[i]);
    if (!Upload(records_, records, sizeof(records), why)) return false;
    sbt_.raygenRecord                = records_;
    sbt_.missRecordBase              = records_ + sizeof(Record);
    sbt_.missRecordStrideInBytes     = sizeof(Record);
    sbt_.missRecordCount             = 2;
    sbt_.hitgroupRecordBase          = records_ + 3 * sizeof(Record);
    sbt_.hitgroupRecordStrideInBytes = sizeof(Record);
    sbt_.hitgroupRecordCount         = 2;
    return true;
}

bool OptixBaker::Build(const OptixBuildInput& input, CUdeviceptr& store, OptixTraversableHandle& handle, std::string& why) {
    OptixAccelBuildOptions options{};
    options.buildFlags = OPTIX_BUILD_FLAG_PREFER_FAST_TRACE;
    options.operation  = OPTIX_BUILD_OPERATION_BUILD;
    OptixAccelBufferSizes sizes{};
    if (!Ox(optixAccelComputeMemoryUsage(context_, &options, &input, 1, &sizes), "optixAccelComputeMemoryUsage", why)) return false;
    CUdeviceptr scratch = 0;
    if (!Alloc(scratch, sizes.tempSizeInBytes, why) || !Alloc(store, sizes.outputSizeInBytes, why)) return false;
    const bool ok = Ox(optixAccelBuild(context_, nullptr, &options, &input, 1, scratch, sizes.tempSizeInBytes, store, sizes.outputSizeInBytes, &handle, nullptr, 0), "optixAccelBuild", why) &&
                    Cu(synchronize_(), "cuCtxSynchronize", why);
    Free(scratch);
    return ok;
}

bool OptixBaker::Load(const GpuBakeScene& s, std::string& why) {
    if (!Cu(setCurrent_(cuda_), "cuCtxSetCurrent", why)) return false;
    if (!Upload(vertices_, s.vertices.data(), s.vertices.size() * sizeof(float), why)) return false;
    if (!Upload(indices_, s.indices.data(), s.indices.size() * sizeof(uint32_t), why)) return false;
    // One bottom level a group (what stops light, what glows, the see-through), one top level over them.
    std::vector<OptixInstance> instances;
    for (int g = 0; g < 3; ++g) {
        if (s.groupCount[g] == 0) continue;
        const unsigned flags = g == 2 ? OPTIX_GEOMETRY_FLAG_NONE : OPTIX_GEOMETRY_FLAG_DISABLE_ANYHIT;
        OptixBuildInput input{};
        input.type                         = OPTIX_BUILD_INPUT_TYPE_TRIANGLES;
        auto& t                            = input.triangleArray;
        t.vertexFormat                     = OPTIX_VERTEX_FORMAT_FLOAT3;
        t.vertexStrideInBytes              = 3 * sizeof(float);
        t.numVertices                      = static_cast<unsigned>(s.vertices.size() / 3);
        t.vertexBuffers                    = &vertices_;
        t.indexFormat                      = OPTIX_INDICES_FORMAT_UNSIGNED_INT3;
        t.indexStrideInBytes               = 3 * sizeof(uint32_t);
        t.numIndexTriplets                 = s.groupCount[g];
        t.indexBuffer                      = indices_ + static_cast<CUdeviceptr>(s.groupFirst[g]) * 3 * sizeof(uint32_t);
        t.flags                            = &flags;
        t.numSbtRecords                    = 1;
        OptixTraversableHandle handle      = 0;
        if (!Build(input, gas_[g], handle, why)) return false;
        OptixInstance inst{};
        inst.transform[0] = inst.transform[5] = inst.transform[10] = 1.0f;
        inst.instanceId        = s.groupFirst[g];
        inst.sbtOffset         = 0;
        inst.visibilityMask    = g == 1 ? BAKE_MASK_LAMP : BAKE_MASK_SOLID;
        inst.flags             = OPTIX_INSTANCE_FLAG_NONE;
        inst.traversableHandle = handle;
        instances.push_back(inst);
    }
    if (instances.empty()) return why = "nothing to trace", false;
    if (!Upload(instances_, instances.data(), instances.size() * sizeof(OptixInstance), why)) return false;
    OptixBuildInput top{};
    top.type                       = OPTIX_BUILD_INPUT_TYPE_INSTANCES;
    top.instanceArray.instances    = instances_;
    top.instanceArray.numInstances = static_cast<unsigned>(instances.size());
    if (!Build(top, ias_, scene_, why)) return false;

    const std::pair<const void*, size_t> parts[kData] = {
        {s.boxes.data(), s.boxes.size() * sizeof(gpu::GBox)},          {s.nodes.data(), s.nodes.size() * sizeof(gpu::GNode)},
        {s.patches.data(), s.patches.size() * sizeof(gpu::GPatch)},    {s.lamps.data(), s.lamps.size() * sizeof(gpu::GLamp)},
        {s.skyFaces.data(), s.skyFaces.size() * sizeof(gpu::GSkyFace)}, {s.places.data(), s.places.size() * sizeof(gpu::GPlace)},
        {s.faces.data(), s.faces.size() * sizeof(gpu::GFace)},          {s.lighters.data(), s.lighters.size() * sizeof(int32_t)},
        {s.skyData.data(), s.skyData.size() * sizeof(float)},           {s.triBox.data(), s.triBox.size() * sizeof(int32_t)},
    };
    for (int i = 0; i < kData; ++i) {
        if (!Upload(data_[i], parts[i].first, parts[i].second, why)) return false;
        params_.buffers[i] = data_[i];
    }
    capacity_ = 1 << 16;
    if (!Alloc(out_, static_cast<size_t>(capacity_) * sizeof(gpu::GTexel), why) || !Alloc(launch_, sizeof(BakeLaunch), why)) return false;
    params_.buffers[kData] = out_;
    params_.scene          = scene_;
    params_.params.counts  = {static_cast<int>(s.faces.size()), 0, 0, s.rays};
    params_.params.more    = {s.bounces, static_cast<int>(s.nodes.size()), 0, 0};
    return true;
}

bool OptixBaker::Faces(const std::vector<gpu::GFace>& faces, std::string& why) {
    if (!Cu(setCurrent_(cuda_), "cuCtxSetCurrent", why)) return false;
    Free(data_[kFaces]);
    if (!Upload(data_[kFaces], faces.data(), faces.size() * sizeof(gpu::GFace), why)) return false;
    params_.buffers[kFaces] = data_[kFaces];
    params_.params.counts.x = static_cast<int>(faces.size());
    return true;
}

bool OptixBaker::Run(int first, int count, gpu::GTexel* out, std::string& why) {
    if (!Cu(setCurrent_(cuda_), "cuCtxSetCurrent", why)) return false;
    for (int done = 0; done < count;) {
        const int n            = std::min(count - done, capacity_);
        params_.params.counts.y = first + done;
        params_.params.counts.z = n;
        if (!Cu(memcpyHtoD_(launch_, &params_, sizeof(params_)), "cuMemcpyHtoD", why)) return false;
        if (!Ox(optixLaunch(pipeline_, nullptr, launch_, sizeof(BakeLaunch), &sbt_, static_cast<unsigned>(n), 1, 1), "optixLaunch", why)) return false;
        if (!Cu(synchronize_(), "cuCtxSynchronize", why)) return false;
        if (!Cu(memcpyDtoH_(out + done, out_, static_cast<size_t>(n) * sizeof(gpu::GTexel)), "cuMemcpyDtoH", why)) return false;
        done += n;
    }
    return true;
}

void OptixBaker::Drop() {
    if (cuda_ && setCurrent_) setCurrent_(cuda_);
    if (pipeline_) optixPipelineDestroy(pipeline_);
    for (OptixProgramGroup g : groups_)
        if (g) optixProgramGroupDestroy(g);
    if (module_) optixModuleDestroy(module_);
    if (context_) optixDeviceContextDestroy(context_);
    if (memFree_) {
        for (CUdeviceptr* p : {&records_, &vertices_, &indices_, &instances_, &ias_, &out_, &launch_}) Free(*p);
        for (CUdeviceptr& p : gas_) Free(p);
        for (CUdeviceptr& p : data_) Free(p);
    }
    if (cuda_ && release_) release_(device_);
    if (lib_) FreeLibrary(lib_);
    pipeline_ = nullptr, module_ = nullptr, context_ = nullptr, cuda_ = nullptr, lib_ = nullptr;
}

}  // namespace

std::unique_ptr<GpuBaker> MakeOptixBaker(std::string& why) {
    auto b = std::make_unique<OptixBaker>();
    if (!b->Start(why)) return nullptr;
    return b;
}

}  // namespace loco
#endif
