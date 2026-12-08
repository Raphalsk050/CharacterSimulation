#pragma once
// A room's lightmap against the same room baked finer everywhere (LightTool.cpp).
#include <vector>

#include "world/Level.h"
#include "world/LightBake.h"

struct MapOff {
    // Over the whole map's texels that are seen (not in something: a cupboard, a panel laid on a
    // wall): how far the map reads from it, all of it as a share of all the light, and texel by
    // texel as a share of the texel's light (no less than a quarter of its face's mean): the
    // middle, nine in ten, 99 in 100 and the worst, in percent. mean < 0: nothing to compare.
    float mean = -1.0f, half = 0.0f, nine = 0.0f, ninetyNine = 0.0f, worst = 0.0f;
    int   texels = 0, hidden = 0;
    // The worst texel: its face, where in the whole map's chart, and the two lights.
    size_t worstBox = 0;
    int    worstFace = 0, worstI = 0, worstJ = 0;
    float  worstGot = 0.0f, worstTruth = 0.0f;
    struct Face {
        size_t box;
        int    face, w, h, mw, mh, count;
        double light, got, off;  // the whole map's light, the map's, and how far apart, summed
    };
    std::vector<Face> faces;  // the faces, the most off first
};
// lo..hi: the place the boxes that may hide a texel stand in (and half a metre round it).
MapOff LightmapOff(const loco::Level& level, const loco::Lightmap& map, const loco::Lightmap& whole, const glm::vec3& lo, const glm::vec3& hi);
