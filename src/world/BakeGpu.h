#pragma once
// The lightmap bake's texels on the graphics card's ray tracing cores (LightBake.cpp hands them
// over; gpu/bake_common.h works each one out): through Vulkan ray queries (BakeVulkan.cpp) or
// through OptiX (BakeOptix.cpp). Neither needs a window: the bake runs on any thread.
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "world/gpu/bake_types.h"

namespace loco {

struct GpuBakeScene {
    std::vector<gpu::GBox>     boxes;  // the tracer's, in its order
    std::vector<gpu::GNode>    nodes;
    std::vector<gpu::GPatch>   patches;
    std::vector<gpu::GLamp>    lamps;
    std::vector<gpu::GSkyFace> skyFaces;
    std::vector<gpu::GPlace>   places;
    std::vector<gpu::GFace>    faces;
    std::vector<int32_t>       lighters;  // each face's, patch indices
    std::vector<float>         skyData;   // the skies' tables and pictures, rgb
    // The boxes as triangles for the ray tracing cores, each wound counter-clockwise seen from
    // outside (a ray from inside a solid box meets a back face: it is stopped there, no light).
    // Three groups, one after the other: what stops light, what glows, and the see-through (a
    // tree's crown, whose back faces do not count).
    std::vector<float>    vertices;  // x y z
    std::vector<uint32_t> indices;   // 3 a triangle
    std::vector<int32_t>  triBox;    // the box of each triangle
    uint32_t              groupFirst[3] = {0, 0, 0}, groupCount[3] = {0, 0, 0};  // triangles
    int                   texels  = 0;    // all faces' together
    int                   rays    = 128;  // a texel
    int                   bounces = 12;   // surfaces followed on from the first each ray meets, at most
};

class GpuBaker {
   public:
    virtual ~GpuBaker() = default;
    // "vulkan" or "optix"; null where it cannot run here (why: the reason).
    static std::unique_ptr<GpuBaker> Make(const std::string& which, std::string& why);
    virtual const char* Name() const = 0;
    virtual bool        Load(const GpuBakeScene& scene, std::string& why) = 0;
    // The faces whose texels the next runs work out, in place of the scene's (the same lighters).
    virtual bool Faces(const std::vector<gpu::GFace>& faces, std::string& why) = 0;
    // Texels [first, first + count) of all the faces': their results into out.
    virtual bool Run(int first, int count, gpu::GTexel* out, std::string& why) = 0;
};

std::unique_ptr<GpuBaker> MakeVulkanBaker(std::string& why);
std::unique_ptr<GpuBaker> MakeOptixBaker(std::string& why);

}  // namespace loco
