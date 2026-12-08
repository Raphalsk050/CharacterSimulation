// The lightmap bake's texels through Vulkan ray queries (BakeGpu.h): a compute shader (gpu/bake.comp)
// whose rays go through the ray tracing cores. Headless: an instance and a device of their own, no
// window, made and dropped with each bake. vulkan-1.dll is loaded here, so a computer without it
// bakes on the processor.
#include "world/BakeGpu.h"

#if LOCO_BAKE_VULKAN
#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <algorithm>
#include <cstring>

namespace loco {
namespace {

const uint32_t kBakeSpirv[] =
#include "bake_comp.spv.h"
    ;

#define LOCO_VK_INSTANCE(X)                                                                                                                                    \
    X(vkDestroyInstance) X(vkEnumeratePhysicalDevices) X(vkGetPhysicalDeviceProperties) X(vkGetPhysicalDeviceQueueFamilyProperties)                            \
    X(vkEnumerateDeviceExtensionProperties) X(vkGetPhysicalDeviceFeatures2) X(vkGetPhysicalDeviceProperties2) X(vkGetPhysicalDeviceMemoryProperties)            \
    X(vkCreateDevice) X(vkGetDeviceProcAddr)
#define LOCO_VK_DEVICE(X)                                                                                                                                      \
    X(vkDestroyDevice) X(vkGetDeviceQueue) X(vkCreateBuffer) X(vkDestroyBuffer) X(vkGetBufferMemoryRequirements) X(vkAllocateMemory) X(vkFreeMemory)            \
    X(vkBindBufferMemory) X(vkMapMemory) X(vkUnmapMemory) X(vkGetBufferDeviceAddress) X(vkCreateCommandPool) X(vkDestroyCommandPool)                           \
    X(vkAllocateCommandBuffers) X(vkBeginCommandBuffer) X(vkEndCommandBuffer) X(vkResetCommandBuffer) X(vkQueueSubmit) X(vkCreateFence) X(vkDestroyFence)      \
    X(vkWaitForFences) X(vkResetFences) X(vkCmdCopyBuffer) X(vkCmdPipelineBarrier) X(vkCreateAccelerationStructureKHR) X(vkDestroyAccelerationStructureKHR)    \
    X(vkGetAccelerationStructureBuildSizesKHR) X(vkCmdBuildAccelerationStructuresKHR) X(vkGetAccelerationStructureDeviceAddressKHR) X(vkCreateShaderModule)     \
    X(vkDestroyShaderModule) X(vkCreateDescriptorSetLayout) X(vkDestroyDescriptorSetLayout) X(vkCreatePipelineLayout) X(vkDestroyPipelineLayout)                \
    X(vkCreateComputePipelines) X(vkDestroyPipeline) X(vkCreateDescriptorPool) X(vkDestroyDescriptorPool) X(vkAllocateDescriptorSets)                           \
    X(vkUpdateDescriptorSets) X(vkCmdBindPipeline) X(vkCmdBindDescriptorSets) X(vkCmdPushConstants) X(vkCmdDispatch)

constexpr int kStorage = 11;  // the shader's storage buffers, bindings 1..11 (the last its results)

class VulkanBaker final : public GpuBaker {
   public:
    ~VulkanBaker() override { Drop(); }
    const char* Name() const override { return name_.c_str(); }
    bool        Start(std::string& why);
    bool        Load(const GpuBakeScene& scene, std::string& why) override;
    bool        Faces(const std::vector<gpu::GFace>& faces, std::string& why) override;
    bool        Run(int first, int count, gpu::GTexel* out, std::string& why) override;

   private:
    struct Buffer {
        VkBuffer        buf     = VK_NULL_HANDLE;
        VkDeviceMemory  mem     = VK_NULL_HANDLE;
        VkDeviceSize    size    = 0;
        void*           mapped  = nullptr;
        VkDeviceAddress address = 0;
    };
    bool Fail(std::string& why, const char* what, VkResult r) {
        why = std::string(what) + " failed (" + std::to_string(static_cast<int>(r)) + ")";
        return false;
    }
    bool Make(Buffer& b, VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags props, std::string& why);
    void Free(Buffer& b);
    bool Upload(Buffer& b, const void* data, size_t bytes, VkBufferUsageFlags usage, std::string& why);
    template <class F>
    bool Submit(F record, std::string& why);
    bool Accel(VkAccelerationStructureTypeKHR type, const VkAccelerationStructureGeometryKHR& geometry, uint32_t primitives, VkAccelerationStructureKHR& as, Buffer& store,
               std::string& why);
    void Drop();

#define LOCO_VK_DECL(f) PFN_##f f = nullptr;
    LOCO_VK_INSTANCE(LOCO_VK_DECL)
    LOCO_VK_DEVICE(LOCO_VK_DECL)
#undef LOCO_VK_DECL
    HMODULE                          lib_      = nullptr;
    VkInstance                       instance_ = VK_NULL_HANDLE;
    VkPhysicalDevice                 phys_     = VK_NULL_HANDLE;
    VkDevice                         device_   = VK_NULL_HANDLE;
    VkQueue                          queue_    = VK_NULL_HANDLE;
    uint32_t                         family_   = 0;
    VkCommandPool                    pool_     = VK_NULL_HANDLE;
    VkCommandBuffer                  cmd_      = VK_NULL_HANDLE;
    VkFence                          fence_    = VK_NULL_HANDLE;
    VkPhysicalDeviceMemoryProperties memory_{};
    VkDeviceSize                     scratchAlign_ = 256;
    std::string                      name_ = "Vulkan ray queries";

    Buffer                     vertices_, indices_, instances_, out_, readback_;
    Buffer                     data_[kStorage - 1];
    Buffer                     blasStore_[3], tlasStore_;
    VkAccelerationStructureKHR blas_[3] = {VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE}, tlas_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout      setLayout_ = VK_NULL_HANDLE;
    VkPipelineLayout           layout_    = VK_NULL_HANDLE;
    VkPipeline                 pipeline_  = VK_NULL_HANDLE;
    VkDescriptorPool           descPool_  = VK_NULL_HANDLE;
    VkDescriptorSet            set_       = VK_NULL_HANDLE;
    int                        capacity_ = 0, faces_ = 0, nodes_ = 0, rays_ = 0, bounces_ = 0;
};

bool VulkanBaker::Start(std::string& why) {
    lib_ = LoadLibraryA("vulkan-1.dll");
    if (!lib_) return why = "no vulkan-1.dll", false;
    const auto gipa = reinterpret_cast<PFN_vkGetInstanceProcAddr>(reinterpret_cast<void*>(GetProcAddress(lib_, "vkGetInstanceProcAddr")));
    const auto createInstance = gipa ? reinterpret_cast<PFN_vkCreateInstance>(gipa(VK_NULL_HANDLE, "vkCreateInstance")) : nullptr;
    if (!createInstance) return why = "no vkCreateInstance", false;
    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "loco light bake";
    app.apiVersion       = VK_API_VERSION_1_2;
    VkInstanceCreateInfo ici{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    ici.pApplicationInfo = &app;
    if (VkResult r = createInstance(&ici, nullptr, &instance_); r != VK_SUCCESS) return Fail(why, "vkCreateInstance", r);
#define LOCO_VK_LOAD(f)                                                                                                                                        \
    f = reinterpret_cast<PFN_##f>(gipa(instance_, #f));                                                                                                        \
    if (!f) return why = "no " #f, false;
    LOCO_VK_INSTANCE(LOCO_VK_LOAD)
#undef LOCO_VK_LOAD
    // A device whose rays can go through ray tracing cores, a discrete one first.
    uint32_t n = 0;
    vkEnumeratePhysicalDevices(instance_, &n, nullptr);
    std::vector<VkPhysicalDevice> all(n);
    vkEnumeratePhysicalDevices(instance_, &n, all.data());
    const char* const wanted[] = {VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME, VK_KHR_RAY_QUERY_EXTENSION_NAME, VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME};
    for (int pass = 0; pass < 2 && !phys_; ++pass) {
        for (VkPhysicalDevice d : all) {
            VkPhysicalDeviceProperties props;
            vkGetPhysicalDeviceProperties(d, &props);
            if (pass == 0 && props.deviceType != VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) continue;
            if (props.apiVersion < VK_API_VERSION_1_2) continue;
            uint32_t e = 0;
            vkEnumerateDeviceExtensionProperties(d, nullptr, &e, nullptr);
            std::vector<VkExtensionProperties> ext(e);
            vkEnumerateDeviceExtensionProperties(d, nullptr, &e, ext.data());
            bool all3 = true;
            for (const char* w : wanted) {
                bool has = false;
                for (const VkExtensionProperties& x : ext) has = has || std::strcmp(x.extensionName, w) == 0;
                all3 = all3 && has;
            }
            if (!all3) continue;
            uint32_t q = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(d, &q, nullptr);
            std::vector<VkQueueFamilyProperties> qf(q);
            vkGetPhysicalDeviceQueueFamilyProperties(d, &q, qf.data());
            for (uint32_t i = 0; i < q && !phys_; ++i) {
                if (qf[i].queueFlags & VK_QUEUE_COMPUTE_BIT) phys_ = d, family_ = i, name_ = std::string("Vulkan ray queries on ") + props.deviceName;
            }
            if (phys_) break;
        }
    }
    if (!phys_) return why = "no device with ray queries", false;
    VkPhysicalDeviceAccelerationStructurePropertiesKHR asProps{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR};
    VkPhysicalDeviceProperties2                        props2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, &asProps};
    vkGetPhysicalDeviceProperties2(phys_, &props2);
    scratchAlign_ = std::max<VkDeviceSize>(asProps.minAccelerationStructureScratchOffsetAlignment, 1);
    vkGetPhysicalDeviceMemoryProperties(phys_, &memory_);

    VkPhysicalDeviceRayQueryFeaturesKHR              rq{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};
    VkPhysicalDeviceAccelerationStructureFeaturesKHR as{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR, &rq};
    VkPhysicalDeviceVulkan12Features                 v12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES, &as};
    VkPhysicalDeviceFeatures2                        f2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2, &v12};
    vkGetPhysicalDeviceFeatures2(phys_, &f2);
    if (!rq.rayQuery || !as.accelerationStructure || !v12.bufferDeviceAddress) return why = "ray queries not supported", false;
    VkPhysicalDeviceRayQueryFeaturesKHR              rqOn{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};
    VkPhysicalDeviceAccelerationStructureFeaturesKHR asOn{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR, &rqOn};
    VkPhysicalDeviceVulkan12Features                 v12On{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES, &asOn};
    rqOn.rayQuery               = VK_TRUE;
    asOn.accelerationStructure  = VK_TRUE;
    v12On.bufferDeviceAddress   = VK_TRUE;
    const float             priority = 1.0f;
    VkDeviceQueueCreateInfo qci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    qci.queueFamilyIndex = family_;
    qci.queueCount       = 1;
    qci.pQueuePriorities = &priority;
    VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, &v12On};
    dci.queueCreateInfoCount    = 1;
    dci.pQueueCreateInfos       = &qci;
    dci.enabledExtensionCount   = 3;
    dci.ppEnabledExtensionNames = wanted;
    if (VkResult r = vkCreateDevice(phys_, &dci, nullptr, &device_); r != VK_SUCCESS) return Fail(why, "vkCreateDevice", r);
#define LOCO_VK_LOAD(f)                                                                                                                                        \
    f = reinterpret_cast<PFN_##f>(vkGetDeviceProcAddr(device_, #f));                                                                                           \
    if (!f) return why = "no " #f, false;
    LOCO_VK_DEVICE(LOCO_VK_LOAD)
#undef LOCO_VK_LOAD
    vkGetDeviceQueue(device_, family_, 0, &queue_);
    VkCommandPoolCreateInfo pci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pci.flags            = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    pci.queueFamilyIndex = family_;
    if (VkResult r = vkCreateCommandPool(device_, &pci, nullptr, &pool_); r != VK_SUCCESS) return Fail(why, "vkCreateCommandPool", r);
    VkCommandBufferAllocateInfo cai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    cai.commandPool        = pool_;
    cai.level              = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cai.commandBufferCount = 1;
    if (VkResult r = vkAllocateCommandBuffers(device_, &cai, &cmd_); r != VK_SUCCESS) return Fail(why, "vkAllocateCommandBuffers", r);
    VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    if (VkResult r = vkCreateFence(device_, &fci, nullptr, &fence_); r != VK_SUCCESS) return Fail(why, "vkCreateFence", r);
    return true;
}

bool VulkanBaker::Make(Buffer& b, VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags props, std::string& why) {
    b.size = std::max<VkDeviceSize>(size, 16);  // (none may be empty)
    VkBufferCreateInfo bci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bci.size  = b.size;
    bci.usage = usage;
    if (VkResult r = vkCreateBuffer(device_, &bci, nullptr, &b.buf); r != VK_SUCCESS) return Fail(why, "vkCreateBuffer", r);
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(device_, b.buf, &req);
    uint32_t type = UINT32_MAX;
    for (uint32_t i = 0; i < memory_.memoryTypeCount && type == UINT32_MAX; ++i) {
        if ((req.memoryTypeBits & (1u << i)) && (memory_.memoryTypes[i].propertyFlags & props) == props) type = i;
    }
    if (type == UINT32_MAX) {
        vkDestroyBuffer(device_, b.buf, nullptr);
        b = Buffer{};
        return why = "no memory of the kind wanted", false;
    }
    VkMemoryAllocateFlagsInfo flags{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO};
    flags.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
    VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, (usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) ? &flags : nullptr};
    mai.allocationSize  = req.size;
    mai.memoryTypeIndex = type;
    if (VkResult r = vkAllocateMemory(device_, &mai, nullptr, &b.mem); r != VK_SUCCESS) return Fail(why, "vkAllocateMemory", r);
    vkBindBufferMemory(device_, b.buf, b.mem, 0);
    if (props & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) vkMapMemory(device_, b.mem, 0, VK_WHOLE_SIZE, 0, &b.mapped);
    if (usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) {
        VkBufferDeviceAddressInfo ai{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO};
        ai.buffer = b.buf;
        b.address = vkGetBufferDeviceAddress(device_, &ai);
    }
    return true;
}

void VulkanBaker::Free(Buffer& b) {
    if (b.buf) vkDestroyBuffer(device_, b.buf, nullptr);
    if (b.mem) vkFreeMemory(device_, b.mem, nullptr);
    b = Buffer{};
}

template <class F>
bool VulkanBaker::Submit(F record, std::string& why) {
    vkResetCommandBuffer(cmd_, 0);
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd_, &bi);
    record(cmd_);
    vkEndCommandBuffer(cmd_);
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1;
    si.pCommandBuffers    = &cmd_;
    vkResetFences(device_, 1, &fence_);
    if (VkResult r = vkQueueSubmit(queue_, 1, &si, fence_); r != VK_SUCCESS) return Fail(why, "vkQueueSubmit", r);
    if (VkResult r = vkWaitForFences(device_, 1, &fence_, VK_TRUE, UINT64_MAX); r != VK_SUCCESS) return Fail(why, "vkWaitForFences", r);
    return true;
}

bool VulkanBaker::Upload(Buffer& b, const void* data, size_t bytes, VkBufferUsageFlags usage, std::string& why) {
    if (!Make(b, bytes, usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, why)) return false;
    if (bytes == 0) return true;
    Buffer staging;
    if (!Make(staging, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, why)) return false;
    std::memcpy(staging.mapped, data, bytes);
    const bool ok = Submit(
        [&](VkCommandBuffer c) {
            VkBufferCopy copy{0, 0, bytes};
            vkCmdCopyBuffer(c, staging.buf, b.buf, 1, &copy);
        },
        why);
    Free(staging);
    return ok;
}

bool VulkanBaker::Accel(VkAccelerationStructureTypeKHR type, const VkAccelerationStructureGeometryKHR& geometry, uint32_t primitives, VkAccelerationStructureKHR& as,
                        Buffer& store, std::string& why) {
    VkAccelerationStructureBuildGeometryInfoKHR info{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    info.type          = type;
    info.flags         = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
    info.mode          = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    info.geometryCount = 1;
    info.pGeometries   = &geometry;
    VkAccelerationStructureBuildSizesInfoKHR sizes{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    vkGetAccelerationStructureBuildSizesKHR(device_, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &info, &primitives, &sizes);
    if (!Make(store, sizes.accelerationStructureSize, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
              VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, why))
        return false;
    VkAccelerationStructureCreateInfoKHR aci{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
    aci.buffer = store.buf;
    aci.size   = sizes.accelerationStructureSize;
    aci.type   = type;
    if (VkResult r = vkCreateAccelerationStructureKHR(device_, &aci, nullptr, &as); r != VK_SUCCESS) return Fail(why, "vkCreateAccelerationStructureKHR", r);
    Buffer scratch;
    if (!Make(scratch, sizes.buildScratchSize + scratchAlign_, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
              VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, why))
        return false;
    info.dstAccelerationStructure  = as;
    info.scratchData.deviceAddress = (scratch.address + scratchAlign_ - 1) / scratchAlign_ * scratchAlign_;
    VkAccelerationStructureBuildRangeInfoKHR        range{primitives, 0, 0, 0};
    const VkAccelerationStructureBuildRangeInfoKHR* ranges = &range;
    const bool ok = Submit([&](VkCommandBuffer c) { vkCmdBuildAccelerationStructuresKHR(c, 1, &info, &ranges); }, why);
    Free(scratch);
    return ok;
}

bool VulkanBaker::Load(const GpuBakeScene& s, std::string& why) {
    faces_   = static_cast<int>(s.faces.size());
    nodes_   = static_cast<int>(s.nodes.size());
    rays_    = s.rays;
    bounces_ = s.bounces;
    const VkBufferUsageFlags input = VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
    if (!Upload(vertices_, s.vertices.data(), s.vertices.size() * sizeof(float), input, why)) return false;
    if (!Upload(indices_, s.indices.data(), s.indices.size() * sizeof(uint32_t), input, why)) return false;
    // One bottom level a group (what stops light, what glows, the see-through), one top level over them.
    std::vector<VkAccelerationStructureInstanceKHR> instances;
    for (int g = 0; g < 3; ++g) {
        if (s.groupCount[g] == 0) continue;
        VkAccelerationStructureGeometryKHR geo{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
        geo.geometryType                       = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
        geo.flags                              = g == 2 ? 0 : VK_GEOMETRY_OPAQUE_BIT_KHR;
        auto& tri                              = geo.geometry.triangles;
        tri.sType                              = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
        tri.vertexFormat                       = VK_FORMAT_R32G32B32_SFLOAT;
        tri.vertexData.deviceAddress           = vertices_.address;
        tri.vertexStride                       = 3 * sizeof(float);
        tri.maxVertex                          = static_cast<uint32_t>(s.vertices.size() / 3) - 1;
        tri.indexType                          = VK_INDEX_TYPE_UINT32;
        tri.indexData.deviceAddress            = indices_.address + static_cast<VkDeviceAddress>(s.groupFirst[g]) * 3 * sizeof(uint32_t);
        if (!Accel(VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR, geo, s.groupCount[g], blas_[g], blasStore_[g], why)) return false;
        VkAccelerationStructureDeviceAddressInfoKHR ai{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR};
        ai.accelerationStructure = blas_[g];
        VkAccelerationStructureInstanceKHR inst{};
        inst.transform.matrix[0][0] = inst.transform.matrix[1][1] = inst.transform.matrix[2][2] = 1.0f;
        inst.instanceCustomIndex = s.groupFirst[g];
        inst.mask                = g == 1 ? BAKE_MASK_LAMP : BAKE_MASK_SOLID;
        // Wound counter-clockwise seen from outside, which the ray queries take as the front as
        // they are (with VK_GEOMETRY_INSTANCE_TRIANGLE_FRONT_COUNTERCLOCKWISE_BIT_KHR the rays from
        // a room went through its walls: the bounce came out twice the reference's).
        inst.flags                          = 0;
        inst.accelerationStructureReference = vkGetAccelerationStructureDeviceAddressKHR(device_, &ai);
        instances.push_back(inst);
    }
    if (instances.empty()) return why = "nothing to trace", false;
    if (!Upload(instances_, instances.data(), instances.size() * sizeof(VkAccelerationStructureInstanceKHR), input, why)) return false;
    VkAccelerationStructureGeometryKHR top{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
    top.geometryType                       = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    top.geometry.instances.sType           = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
    top.geometry.instances.data.deviceAddress = instances_.address;
    if (!Accel(VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR, top, static_cast<uint32_t>(instances.size()), tlas_, tlasStore_, why)) return false;

    const VkBufferUsageFlags storage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    const std::pair<const void*, size_t> parts[kStorage - 1] = {
        {s.boxes.data(), s.boxes.size() * sizeof(gpu::GBox)},          {s.nodes.data(), s.nodes.size() * sizeof(gpu::GNode)},
        {s.patches.data(), s.patches.size() * sizeof(gpu::GPatch)},    {s.lamps.data(), s.lamps.size() * sizeof(gpu::GLamp)},
        {s.skyFaces.data(), s.skyFaces.size() * sizeof(gpu::GSkyFace)}, {s.places.data(), s.places.size() * sizeof(gpu::GPlace)},
        {s.faces.data(), s.faces.size() * sizeof(gpu::GFace)},          {s.lighters.data(), s.lighters.size() * sizeof(int32_t)},
        {s.skyData.data(), s.skyData.size() * sizeof(float)},           {s.triBox.data(), s.triBox.size() * sizeof(int32_t)},
    };
    for (int i = 0; i < kStorage - 1; ++i) {
        if (!Upload(data_[i], parts[i].first, parts[i].second, storage, why)) return false;
    }
    capacity_ = 1 << 16;
    if (!Make(out_, static_cast<VkDeviceSize>(capacity_) * sizeof(gpu::GTexel), storage | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, why)) return false;
    if (!Make(readback_, out_.size, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
              VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT | VK_MEMORY_PROPERTY_HOST_CACHED_BIT, why) &&
        !Make(readback_, out_.size, VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, why))
        return false;

    // The pipeline: the acceleration structure, the storage buffers, the run's numbers pushed.
    VkDescriptorSetLayoutBinding bindings[kStorage + 1]{};
    for (int i = 0; i <= kStorage; ++i) {
        bindings[i].binding         = static_cast<uint32_t>(i);
        bindings[i].descriptorType  = i == 0 ? VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[i].descriptorCount = 1;
        bindings[i].stageFlags      = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = kStorage + 1;
    lci.pBindings    = bindings;
    if (VkResult r = vkCreateDescriptorSetLayout(device_, &lci, nullptr, &setLayout_); r != VK_SUCCESS) return Fail(why, "vkCreateDescriptorSetLayout", r);
    VkPushConstantRange      push{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(gpu::GParams)};
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount         = 1;
    plci.pSetLayouts            = &setLayout_;
    plci.pushConstantRangeCount = 1;
    plci.pPushConstantRanges    = &push;
    if (VkResult r = vkCreatePipelineLayout(device_, &plci, nullptr, &layout_); r != VK_SUCCESS) return Fail(why, "vkCreatePipelineLayout", r);
    VkShaderModuleCreateInfo smci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    smci.codeSize = sizeof(kBakeSpirv);
    smci.pCode    = kBakeSpirv;
    VkShaderModule module = VK_NULL_HANDLE;
    if (VkResult r = vkCreateShaderModule(device_, &smci, nullptr, &module); r != VK_SUCCESS) return Fail(why, "vkCreateShaderModule", r);
    VkComputePipelineCreateInfo cpci{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    cpci.stage.sType  = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    cpci.stage.stage  = VK_SHADER_STAGE_COMPUTE_BIT;
    cpci.stage.module = module;
    cpci.stage.pName  = "main";
    cpci.layout       = layout_;
    const VkResult made = vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &cpci, nullptr, &pipeline_);
    vkDestroyShaderModule(device_, module, nullptr);
    if (made != VK_SUCCESS) return Fail(why, "vkCreateComputePipelines", made);
    VkDescriptorPoolSize sizes[2] = {{VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1}, {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kStorage}};
    VkDescriptorPoolCreateInfo dpci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    dpci.maxSets       = 1;
    dpci.poolSizeCount = 2;
    dpci.pPoolSizes    = sizes;
    if (VkResult r = vkCreateDescriptorPool(device_, &dpci, nullptr, &descPool_); r != VK_SUCCESS) return Fail(why, "vkCreateDescriptorPool", r);
    VkDescriptorSetAllocateInfo dsai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    dsai.descriptorPool     = descPool_;
    dsai.descriptorSetCount = 1;
    dsai.pSetLayouts        = &setLayout_;
    if (VkResult r = vkAllocateDescriptorSets(device_, &dsai, &set_); r != VK_SUCCESS) return Fail(why, "vkAllocateDescriptorSets", r);
    VkWriteDescriptorSetAccelerationStructureKHR asw{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR};
    asw.accelerationStructureCount = 1;
    asw.pAccelerationStructures    = &tlas_;
    VkDescriptorBufferInfo infos[kStorage];
    VkWriteDescriptorSet   writes[kStorage + 1]{};
    writes[0].sType           = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[0].pNext           = &asw;
    writes[0].dstSet          = set_;
    writes[0].dstBinding      = 0;
    writes[0].descriptorCount = 1;
    writes[0].descriptorType  = VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
    for (int i = 0; i < kStorage; ++i) {
        infos[i]                      = {i < kStorage - 1 ? data_[i].buf : out_.buf, 0, VK_WHOLE_SIZE};
        writes[i + 1].sType           = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[i + 1].dstSet          = set_;
        writes[i + 1].dstBinding      = static_cast<uint32_t>(i + 1);
        writes[i + 1].descriptorCount = 1;
        writes[i + 1].descriptorType  = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[i + 1].pBufferInfo     = &infos[i];
    }
    vkUpdateDescriptorSets(device_, kStorage + 1, writes, 0, nullptr);
    return true;
}

bool VulkanBaker::Faces(const std::vector<gpu::GFace>& faces, std::string& why) {
    constexpr int kFaces = 6;  // (binding 7)
    Free(data_[kFaces]);
    if (!Upload(data_[kFaces], faces.data(), faces.size() * sizeof(gpu::GFace), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, why)) return false;
    faces_ = static_cast<int>(faces.size());
    VkDescriptorBufferInfo info{data_[kFaces].buf, 0, VK_WHOLE_SIZE};
    VkWriteDescriptorSet   write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet          = set_;
    write.dstBinding      = kFaces + 1;
    write.descriptorCount = 1;
    write.descriptorType  = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    write.pBufferInfo     = &info;
    vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
    return true;
}

bool VulkanBaker::Run(int first, int count, gpu::GTexel* out, std::string& why) {
    for (int done = 0; done < count;) {
        const int     n = std::min(count - done, capacity_);
        gpu::GParams p{};
        p.counts = {faces_, first + done, n, rays_};
        p.more   = {bounces_, nodes_, 0, 0};
        const bool ok = Submit(
            [&](VkCommandBuffer c) {
                vkCmdBindPipeline(c, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
                vkCmdBindDescriptorSets(c, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 1, &set_, 0, nullptr);
                vkCmdPushConstants(c, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(p), &p);
                vkCmdDispatch(c, static_cast<uint32_t>((n + 63) / 64), 1, 1);
                VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
                mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
                mb.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
                vkCmdPipelineBarrier(c, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
                VkBufferCopy copy{0, 0, static_cast<VkDeviceSize>(n) * sizeof(gpu::GTexel)};
                vkCmdCopyBuffer(c, out_.buf, readback_.buf, 1, &copy);
            },
            why);
        if (!ok) return false;
        std::memcpy(out + done, readback_.mapped, static_cast<size_t>(n) * sizeof(gpu::GTexel));
        done += n;
    }
    return true;
}

void VulkanBaker::Drop() {
    if (device_) {
        if (pipeline_) vkDestroyPipeline(device_, pipeline_, nullptr);
        if (layout_) vkDestroyPipelineLayout(device_, layout_, nullptr);
        if (setLayout_) vkDestroyDescriptorSetLayout(device_, setLayout_, nullptr);
        if (descPool_) vkDestroyDescriptorPool(device_, descPool_, nullptr);
        if (tlas_) vkDestroyAccelerationStructureKHR(device_, tlas_, nullptr);
        for (VkAccelerationStructureKHR& b : blas_)
            if (b) vkDestroyAccelerationStructureKHR(device_, b, nullptr);
        for (Buffer* b : {&vertices_, &indices_, &instances_, &out_, &readback_, &tlasStore_}) Free(*b);
        for (Buffer& b : blasStore_) Free(b);
        for (Buffer& b : data_) Free(b);
        if (fence_) vkDestroyFence(device_, fence_, nullptr);
        if (pool_) vkDestroyCommandPool(device_, pool_, nullptr);
        vkDestroyDevice(device_, nullptr);
    }
    if (instance_) vkDestroyInstance(instance_, nullptr);
    if (lib_) FreeLibrary(lib_);
    device_ = VK_NULL_HANDLE, instance_ = VK_NULL_HANDLE, lib_ = nullptr;
}

}  // namespace

std::unique_ptr<GpuBaker> MakeVulkanBaker(std::string& why) {
    auto b = std::make_unique<VulkanBaker>();
    if (!b->Start(why)) return nullptr;
    return b;
}

}  // namespace loco

#else
namespace loco {
std::unique_ptr<GpuBaker> MakeVulkanBaker(std::string& why) {
    why = "built without the Vulkan SDK";
    return nullptr;
}
}  // namespace loco
#endif

namespace loco {
std::unique_ptr<GpuBaker> GpuBaker::Make(const std::string& which, std::string& why) {
    if (which == "vulkan") return MakeVulkanBaker(why);
    if (which == "optix") return MakeOptixBaker(why);
    why = "no such device: " + which;
    return nullptr;
}
#if !LOCO_BAKE_OPTIX
std::unique_ptr<GpuBaker> MakeOptixBaker(std::string& why) {
    why = "built without OptiX";
    return nullptr;
}
#endif
}  // namespace loco
