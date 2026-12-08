// The lightmap bake's texels through OptiX (BakeOptix.cpp): one launch index a texel, the work
// itself in bake_common.h, as the Vulkan shader (bake.comp) does it. Compiled to PTX by NVRTC when
// the game is built (tools/ptx_embed).
//   Two kinds of ray: the nearest box (where, and which box; -1 met from inside) and whether
//   anything stands in the way (ends at the first hit).
//   See-through boxes (a tree's crown) have an any-hit program: met from outside, a ray goes
//   through by passesThrough, the same hash as the shader's.
#define OPTIX_INCLUDE_COOPERATIVE_VECTOR 0  // (not used; it would want cuda_fp16.h, which is not here)
#include <optix.h>

typedef unsigned int uint;

// GLSL's vectors, as much of them as bake_common.h reads.
struct vec3 {
    float x, y, z;
    __device__ vec3() {}
    __device__ explicit vec3(float s) : x(s), y(s), z(s) {}
    __device__ vec3(float a, float b, float c) : x(a), y(b), z(c) {}
    __device__ float& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    __device__ float  operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};
struct __align__(16) vec4 {
    float x, y, z, w;
    __device__ vec4() {}
    __device__ vec4(float a, float b, float c, float d) : x(a), y(b), z(c), w(d) {}
};
struct __align__(16) ivec4 {
    int x, y, z, w;
};

__device__ __forceinline__ vec3 operator+(vec3 a, vec3 b) { return vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
__device__ __forceinline__ vec3 operator-(vec3 a, vec3 b) { return vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
__device__ __forceinline__ vec3 operator*(vec3 a, vec3 b) { return vec3(a.x * b.x, a.y * b.y, a.z * b.z); }
__device__ __forceinline__ vec3 operator/(vec3 a, vec3 b) { return vec3(a.x / b.x, a.y / b.y, a.z / b.z); }
__device__ __forceinline__ vec3 operator*(vec3 a, float s) { return vec3(a.x * s, a.y * s, a.z * s); }
__device__ __forceinline__ vec3 operator*(float s, vec3 a) { return vec3(a.x * s, a.y * s, a.z * s); }
__device__ __forceinline__ vec3 operator/(vec3 a, float s) { return vec3(a.x / s, a.y / s, a.z / s); }
__device__ __forceinline__ vec3 operator+(vec3 a, float s) { return vec3(a.x + s, a.y + s, a.z + s); }
__device__ __forceinline__ vec3 operator-(vec3 a, float s) { return vec3(a.x - s, a.y - s, a.z - s); }
__device__ __forceinline__ vec3 operator-(vec3 a) { return vec3(-a.x, -a.y, -a.z); }
__device__ __forceinline__ vec3& operator+=(vec3& a, vec3 b) { return a = a + b; }
__device__ __forceinline__ vec3& operator-=(vec3& a, vec3 b) { return a = a - b; }
__device__ __forceinline__ vec3& operator*=(vec3& a, vec3 b) { return a = a * b; }
__device__ __forceinline__ vec3& operator*=(vec3& a, float s) { return a = a * s; }
__device__ __forceinline__ vec3& operator/=(vec3& a, float s) { return a = a / s; }

__device__ __forceinline__ float dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
__device__ __forceinline__ vec3  cross(vec3 a, vec3 b) { return vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
__device__ __forceinline__ float length(vec3 a) { return sqrtf(dot(a, a)); }
__device__ __forceinline__ vec3  normalize(vec3 a) { return a * rsqrtf(dot(a, a)); }
__device__ __forceinline__ float bake_abs(float a) { return fabsf(a); }
__device__ __forceinline__ vec3  bake_abs(vec3 a) { return vec3(fabsf(a.x), fabsf(a.y), fabsf(a.z)); }
__device__ __forceinline__ float bake_min(float a, float b) { return fminf(a, b); }
__device__ __forceinline__ int   bake_min(int a, int b) { return a < b ? a : b; }
__device__ __forceinline__ vec3  bake_min(vec3 a, vec3 b) { return vec3(fminf(a.x, b.x), fminf(a.y, b.y), fminf(a.z, b.z)); }
__device__ __forceinline__ float bake_max(float a, float b) { return fmaxf(a, b); }
__device__ __forceinline__ int   bake_max(int a, int b) { return a > b ? a : b; }
__device__ __forceinline__ vec3  bake_max(vec3 a, vec3 b) { return vec3(fmaxf(a.x, b.x), fmaxf(a.y, b.y), fmaxf(a.z, b.z)); }
__device__ __forceinline__ float bake_clamp(float v, float a, float b) { return fminf(fmaxf(v, a), b); }
__device__ __forceinline__ int   bake_clamp(int v, int a, int b) { return v < a ? a : (v > b ? b : v); }
__device__ __forceinline__ float bake_mix(float a, float b, float t) { return a + (b - a) * t; }
__device__ __forceinline__ vec3  bake_mix(vec3 a, vec3 b, float t) { return a + (b - a) * t; }
#define abs bake_abs
#define min bake_min
#define max bake_max
#define clamp bake_clamp
#define mix bake_mix
#define floor floorf
#define sqrt sqrtf
#define pow powf
#define sin sinf
#define cos cosf
#define asin asinf
#define atan2 atan2f
#define asuint(x) __float_as_uint(x)
#define asint(x) __float_as_int(x)

#include "bake_types.h"

// What a launch is given (BakeOptix.cpp lays it out the same: the numbers, the scene, then one
// pointer a buffer, in bake.comp's binding order).
struct BakeLaunch {
    GParams                params;
    OptixTraversableHandle scene;
    const GBox*            boxes;
    const GNode*           nodes;
    const GPatch*          patches;
    const GLamp*           lamps;
    const GSkyFace*        skyFaces;
    const GPlace*          places;
    const GFace*           faces;
    const int*             lighters;
    const float*           skyData;
    const int*             triBox;
    GTexel*                texels;
};
extern "C" {
__constant__ BakeLaunch launch;
}

#define FN static __device__ __inline__
#define OUT(T) T&
#define BOX(i) launch.boxes[i]
#define NODE(i) launch.nodes[i]
#define PATCH(i) launch.patches[i]
#define LAMP(i) launch.lamps[i]
#define SKYFACE(i) launch.skyFaces[i]
#define PLACE(i) launch.places[i]
#define FACE(i) launch.faces[i]
#define LIGHTER(i) launch.lighters[i]
#define SKYDATA(i) launch.skyData[i]
#define PARAMS launch.params

#include "bake_common.h"

// Both rays traverse and come back (optixTraverse): what they met read where they were cast, no
// closest-hit or miss program called. Each ray still suspends the launch and keeps its state: the
// level bakes in 27 s here, in 7 s through Vulkan's ray queries, which trace inline (the same with
// optixTrace and its programs, with 255 registers, with vectors never indexed through memory).
FN bool rtClosest(vec3 o, vec3 d, float tMax, OUT(float) t, OUT(int) box) {
    t   = 0.0f;
    box = -1;
    if (tMax <= 1e-4f) return false;
    optixTraverse(launch.scene, make_float3(o.x, o.y, o.z), make_float3(d.x, d.y, d.z), 1e-4f, tMax, 0.0f, OptixVisibilityMask(0xFF), OPTIX_RAY_FLAG_NONE, 0, 2, 0);
    if (!optixHitObjectIsHit()) return false;
    t   = optixHitObjectGetRayTmax();
    box = optixIsFrontFaceHit(optixHitObjectGetHitKind()) ? launch.triBox[optixHitObjectGetInstanceId() + optixHitObjectGetPrimitiveIndex()] : -1;
    return true;
}

FN bool rtBlocked(vec3 o, vec3 d, float tMax, bool passLamps) {
    if (tMax <= 1e-4f) return false;
    optixTraverse(launch.scene, make_float3(o.x, o.y, o.z), make_float3(d.x, d.y, d.z), 1e-4f, tMax, 0.0f, OptixVisibilityMask(passLamps ? BAKE_MASK_SOLID : 0xFF),
                  OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT | OPTIX_RAY_FLAG_DISABLE_CLOSESTHIT, 1, 2, 1);
    return optixHitObjectIsHit();
}

static __device__ __forceinline__ int hitBox() { return launch.triBox[optixGetInstanceId() + optixGetPrimitiveIndex()]; }

extern "C" __global__ void __closesthit__closest() {
    optixSetPayload_0(__float_as_uint(optixGetRayTmax()));
    optixSetPayload_1(optixIsFrontFaceHit() ? uint(hitBox() + 2) : 1u);
}
extern "C" __global__ void __miss__closest() { optixSetPayload_1(0u); }
extern "C" __global__ void __miss__shadow() { optixSetPayload_0(0u); }

// A see-through box: met from inside it is not met at all (its way in decided it), met from outside
// it stops the ray or not by passesThrough.
extern "C" __global__ void __anyhit__porous() {
    if (!optixIsFrontFaceHit()) {
        optixIgnoreIntersection();
        return;
    }
    const int    b = hitBox();
    const float3 o = optixGetWorldRayOrigin(), d = optixGetWorldRayDirection();
    if (passesThrough(vec3(o.x, o.y, o.z), vec3(d.x, d.y, d.z), b, launch.boxes[b].center.w)) optixIgnoreIntersection();
}

extern "C" __global__ void __raygen__bake() {
    const int g = int(optixGetLaunchIndex().x);
    if (g >= launch.params.counts.z) return;
    const int texel = launch.params.counts.y + g;
    int       lo = 0, hi = launch.params.counts.x - 1;
    while (lo < hi) {
        const int mid = (lo + hi + 1) / 2;
        if (launch.faces[mid].work.w <= texel) lo = mid;
        else hi = mid - 1;
    }
    vec4 glow, bounce, point;
    bakeTexel(lo, texel - launch.faces[lo].work.w, glow, bounce, point);
    launch.texels[g].glow   = glow;
    launch.texels[g].bounce = bounce;
    launch.texels[g].point  = point;
}
