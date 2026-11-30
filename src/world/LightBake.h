#pragma once
/**
 * LightBake - The light a place holds when nothing in it moves, worked out once: a box of light
 * probes on a regular grid, each the light arriving there from every side (from the sky through
 * the windows, off the walls the sun and the lamps fall on, off what those walls light in turn).
 *
 * Pure CPU, no renderer: rays are traced against the level's boxes (a BVH of them), on every
 * core. The renderer reads the probes as three 3D textures (se::SceneRenderer::SetLightProbes);
 * the tests read them here.
 *
 * A probe is, for each of red, green and blue, four numbers: the irradiance from all round, and
 * its lean towards +X, +Y, +Z. A surface facing n receives a + dot(lean, n).
 */

#include <vector>

#include "world/Level.h"

namespace loco {

struct ProbeVolume {
    glm::vec3          min{0.0f}, max{0.0f};  // the first and the last probe
    int                nx = 0, ny = 0, nz = 0;
    std::vector<float> r, g, b;               // 4 floats a probe; x fastest, then y, then z
    float              skyRef = 0.0f;         // the ambient luma of a probe under the open sky
    // What the bake found (not stored): probes in the open, probes inside something (filled from
    // their neighbours), rays traced, seconds it took.
    int    open = 0, buried = 0;
    size_t rays = 0;
    float  seconds = 0.0f;

    bool   Empty() const { return nx <= 0 || ny <= 0 || nz <= 0; }
    size_t Count() const { return static_cast<size_t>(nx) * static_cast<size_t>(ny) * static_cast<size_t>(nz); }
    // As the shaders read it: the irradiance on a surface at p facing n (read `offset` metres off
    // the surface), and the light there from all round.
    glm::vec3 Irradiance(const glm::vec3& p, const glm::vec3& n, float offset = 0.3f) const;
    glm::vec3 Ambient(const glm::vec3& p) const;
};

struct BakeSun {
    glm::vec3 toSun{0.0f, 1.0f, 0.0f};
    glm::vec3 color{1.0f};
    float     intensity = 0.0f;
};

// The sky as the bake sees it: straight up, at the horizon and below it (what the skybox draws
// for a zone with an open sky), times `scale`.
struct BakeSky {
    glm::vec3 zenith{0.10f, 0.26f, 0.62f}, horizon{0.50f, 0.66f, 0.86f}, below{0.03f, 0.14f, 0.22f};
    float     scale = 0.5f;
    glm::vec3 Radiance(const glm::vec3& dir) const;
};

struct BakeOptions {
    glm::vec3 spacing{0.5f, 0.45f, 0.5f};  // m between probes
    int       rays    = 128;               // from each probe
    int       bounces = 3;                 // times the light is followed off a surface
    float     normalOffset = 0.3f;
    int       threads = 0;                 // 0: every core
};

// Bakes the probes of the box lo..hi (probes start half a spacing in from lo).
ProbeVolume BakeProbes(const Level& level, const glm::vec3& lo, const glm::vec3& hi, const BakeSun& sun, const BakeSky& sky, const BakeOptions& options);

}  // namespace loco
