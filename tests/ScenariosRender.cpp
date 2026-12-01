// What the renderer is given, checked without drawing: the parts of the picture's new features
// that are plain arithmetic (the rest is checked on the pictures themselves: scripts\render_checks.ps1).
//   - render_clusters: the lamps sorted into the cells of the view (SceneRenderer::ClusterLights).
//     A lamp left out of a cell it reaches is a patch of the picture that lamp does not light.
#include <cmath>
#include <vector>

#include <gtc/matrix_transform.hpp>

#include "TestKit.h"
#include "engine/renderer/SceneRenderer.h"

using namespace kit;
using namespace loco;

namespace {

float Hash01(uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return static_cast<float>((state >> 8) & 0xffffffu) / 16777216.0f;
}

void LightClusters(Simulation&, Report& r) {
    using se::SceneRenderer;
    constexpr int kX = SceneRenderer::kClusterX, kY = SceneRenderer::kClusterY, kZ = SceneRenderer::kClusterZ;
    const float   kNear = SceneRenderer::kClusterNear, kFar = SceneRenderer::kClusterFar;
    // Three views (level, looking down, looking up and aside) over the same ninety-six lamps.
    const glm::vec3 eyes[3]    = {{0.0f, 1.7f, 0.0f}, {4.0f, 6.0f, -3.0f}, {-8.0f, 1.2f, 5.0f}};
    const glm::vec3 targets[3] = {{0.0f, 1.5f, -10.0f}, {5.0f, 0.0f, -6.0f}, {-2.0f, 4.0f, 0.0f}};
    const glm::mat4 projection = glm::perspective(glm::radians(60.0f), 16.0f / 9.0f, 0.1f, 500.0f);
    uint32_t        seed       = 12345u;
    std::vector<SceneRenderer::PointLightData> lamps;
    for (int i = 0; i < SceneRenderer::kMaxPointLights; ++i) {
        SceneRenderer::PointLightData l;
        l.Position = {(Hash01(seed) - 0.5f) * 60.0f, Hash01(seed) * 6.0f, (Hash01(seed) - 0.5f) * 60.0f};
        l.Range    = 2.0f + Hash01(seed) * 8.0f;
        lamps.push_back(l);
    }
    int    missed = 0, asked = 0, lit = 0;
    double listed = 0.0, reaching = 0.0;
    for (int v = 0; v < 3; ++v) {
        const glm::mat4       view = glm::lookAt(eyes[v], targets[v], glm::vec3(0.0f, 1.0f, 0.0f));
        std::vector<uint32_t> data;
        r.prefix = v == 0 ? "level view" : v == 1 ? "looking down" : "looking up";
        r.True("the lamps are sorted", SceneRenderer::ClusterLights(view, projection, lamps, data));
        r.Min("a start and a length for every cell", static_cast<float>(data.size()), static_cast<float>(kX * kY * kZ * 2));
        if (data.size() < static_cast<size_t>(kX * kY * kZ * 2)) continue;
        const glm::mat4 back = glm::inverse(projection * view);
        for (int k = 0; k < 20000; ++k) {
            // A point of the view: anywhere on the picture, 20 cm to 90 m ahead.
            const glm::vec2 ndc(Hash01(seed) * 2.0f - 1.0f, Hash01(seed) * 2.0f - 1.0f);
            const float     ahead = 0.2f * std::pow(450.0f, Hash01(seed));
            // The world point this far ahead through that pixel (from the near and far ends of its ray).
            glm::vec4 a = back * glm::vec4(ndc, -1.0f, 1.0f), b = back * glm::vec4(ndc, 1.0f, 1.0f);
            const glm::vec3 from = glm::vec3(a) / a.w, to = glm::vec3(b) / b.w;
            const glm::vec3 dir  = glm::normalize(to - from);
            const glm::vec3 fwd  = glm::normalize(targets[v] - eyes[v]);
            const glm::vec3 p    = eyes[v] + dir * (ahead / glm::dot(dir, fwd));
            // Its cell, as the shader works it out (point_lights.glsl).
            const int cx = std::clamp(static_cast<int>((ndc.x * 0.5f + 0.5f) * kX), 0, kX - 1);
            const int cy = std::clamp(static_cast<int>((ndc.y * 0.5f + 0.5f) * kY), 0, kY - 1);
            const int cz = std::clamp(static_cast<int>(std::log(ahead / kNear) / std::log(kFar / kNear) * kZ), 0, kZ - 1);
            const size_t   at    = 2 * static_cast<size_t>(cx + kX * (cy + kY * cz));
            const uint32_t first = data[at], count = data[at + 1];
            ++asked;
            listed += count;
            int here = 0;
            for (size_t i = 0; i < lamps.size(); ++i) {
                if (glm::distance(p, glm::vec3(lamps[i].Position)) > lamps[i].Range) continue;
                ++here;
                bool found = false;
                for (uint32_t j = 0; j < count && !found; ++j) found = first + j < data.size() && data[first + j] == static_cast<uint32_t>(i);
                missed += found ? 0 : 1;
            }
            reaching += here;
            lit += here > 0 ? 1 : 0;
        }
    }
    r.prefix.clear();
    r.Max("lamps that reach a point and are not in its cell's list", static_cast<float>(missed), 0.0f);
    r.Min("points a lamp reaches (the test has something to find)", static_cast<float>(lit), 3000.0f);
    r.Info("lamps that reach a point, on average", static_cast<float>(reaching / std::max(asked, 1)));
    r.Info("lamps listed for a point, on average", static_cast<float>(listed / std::max(asked, 1)));
    // The point of it: a pixel works out a few lamps, not all ninety-six.
    r.Max("lamps listed for a point, as a share of all", static_cast<float>(listed / std::max(asked, 1)) / static_cast<float>(lamps.size()), 0.25f);

    // A view that is not a perspective has no such cells: said so, and the renderer then works
    // out every lamp for every pixel.
    std::vector<uint32_t> none;
    r.True("a flat (orthographic) view: not sorted", !SceneRenderer::ClusterLights(glm::mat4(1.0f), glm::ortho(-5.0f, 5.0f, -5.0f, 5.0f, 0.1f, 50.0f), lamps, none));
}

}  // namespace

std::vector<kit::Scenario> RenderScenarios() {
    return {
        {"render_clusters", LightClusters},
    };
}

