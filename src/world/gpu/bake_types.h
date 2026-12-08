// The lightmap bake on the graphics card (LightBake.cpp, BakeGpu.h): what it is given and what it
// gives back, read alike by the C++ that fills it, the Vulkan shader (bake.comp, GLSL) and the OptiX
// programs (bake_optix.cu, CUDA). Every member is 16 bytes (four floats or four ints), so the three
// lay the structs out the same way (std430).
#ifndef LOCO_BAKE_TYPES_H
#define LOCO_BAKE_TYPES_H

#if defined(__cplusplus) && !defined(__CUDACC__)
#include <glm.hpp>
namespace loco::gpu {
using vec4  = glm::vec4;
using ivec4 = glm::ivec4;
#endif

// Box flags (GBox::ext.w, their sum as a float: an int's bits there would be a denormal, which
// the card may read as nought).
#define BAKE_LAMP 1   // gives light: shadow rays from what glows pass it
#define BAKE_BALL 2   // a ball filling the box
#define BAKE_PLAIN 4  // a box drawn as a box: the sun and the lamps on it come in the lit patches

// Ray masks: what stops light, and what glows (shadow rays toward what glows skip the second).
#define BAKE_MASK_SOLID 1
#define BAKE_MASK_LAMP 2

// A box of the level as the rays meet it (TraceBox; the tracer's order).
struct GBox {
    vec4 center;    // w: porosity (a tree's crown: the share of rays that cross it)
    vec4 ext;       // half its size; w: flags (1.0f * BAKE_LAMP + ...)
    vec4 rot;       // a quaternion, x y z w
    vec4 albedo;
    vec4 emissive;
};
// The tracer's tree of boxes, for whether a point is inside something.
struct GNode {
    vec4  lo, hi;
    ivec4 kids;  // left, right, first box, boxes (0: an inner node)
};
// What glows, or a lit patch (the sun's and the lamps' light on a face, sent on).
struct GPatch {
    vec4 pos;  // w: area
    vec4 n;
    vec4 radiance;  // w (what glows): the power of the place's glowing patches up to this one, as a share
    vec4 eu, ew;  // half its sides (what glows; a lit patch has none)
};
struct GLamp {
    vec4 pos;    // w: range
    vec4 color;  // w: intensity
    vec4 dir;    // w: cone half angle in degrees (0: all round)
};
struct GSkyFace {
    vec4 c, eu, ew, n;
};
// A baked place: its sun, its sky, its lamps and its holes to the sky.
struct GPlace {
    vec4  lo, hi;    // its bounds
    vec4  toSun;     // w: the sun's intensity
    vec4  sunColor;  // w: the power of what glows that the place's patches stand for (luma x area)
    vec4  zenith;    // w: the sky's scale
    vec4  horizon;
    vec4  below;
    ivec4 sky;       // how it is drawn (0 three colours, 1 a table, 2 a picture), where in skyData, width, height
    ivec4 lamps;     // first, count; sky faces: first, count
    ivec4 skyPatches;  // first, count; what glows (its patches, by power): first, count
};
// A face of a box with a chart: its texels are the bake's work.
struct GFace {
    vec4  center, rot, ext;   // the level's box, half its size (not the tracer's, a hair wider)
    ivec4 shape;              // axis, face (0..5), texels across, texels down
    ivec4 work;               // place, first lighter, lighters, first texel (of all faces')
    ivec4 seed;               // the face's job (the texels' turns), -, -, -
};
// One run: texels [first, first + count) of all the faces'.
struct GParams {
    ivec4 counts;  // faces, first texel, texels, rays a texel
    ivec4 more;    // surfaces followed on from the first each ray meets, the tree's nodes, -, -
};
// A texel's result.
struct GTexel {
    vec4 glow;    // w: 1 seen (looked at from out of everything), 0 not
    vec4 bounce;  // with the sky through the holes; w: the nearest thing the rays met
    vec4 point;   // where it was looked from
};

#if defined(__cplusplus) && !defined(__CUDACC__)
static_assert(sizeof(GBox) == 80 && sizeof(GNode) == 48 && sizeof(GPatch) == 80 && sizeof(GPlace) == 160 && sizeof(GFace) == 96 && sizeof(GTexel) == 48);
}  // namespace loco::gpu
#endif
#endif
