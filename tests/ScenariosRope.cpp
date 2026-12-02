// The engine's rope (engine/physics/Rope.h) on its own: it keeps its length, hangs and comes to
// rest without trembling, lies on what it is laid over without going in, is not thrown by a held
// end that jumps or a frame that moves fast, comes back from a state gone bad, and costs little.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include "TestKit.h"
#include "engine/physics/Rope.h"

#include <gtc/matrix_transform.hpp>

using namespace kit;
using namespace loco;

namespace {

constexpr float kStep = 1.0f / 60.0f;

void StepFor(se::Rope& rope, float seconds, const std::vector<se::RopeCapsule>& on = {}) {
    for (int i = 0, n = static_cast<int>(std::lround(seconds / kStep)); i < n; ++i) rope.Step(kStep, on);
}

bool AllFinite(const se::Rope& rope) {
    for (const glm::vec3& p : rope.Points())
        if (!std::isfinite(p.x + p.y + p.z)) return false;
    return true;
}

float Lowest(const se::Rope& rope) {
    float y = 1e9f;
    for (const glm::vec3& p : rope.Points()) y = std::min(y, p.y);
    return y;
}

float Highest(const se::Rope& rope) {
    float y = -1e9f;
    for (const glm::vec3& p : rope.Points()) y = std::max(y, p.y);
    return y;
}

void RopePhysics(Simulation&, Report& r) {
    se::RopeSettings s;
    s.points = 16, s.length = 1.0f;

    // Held by one end, laid out sideways: it falls, swings and hangs straight down.
    {
        se::Rope rope;
        rope.Init(s, {{0.0f, 2.0f, 0.0f}, {1.0f, 2.0f, 0.0f}});
        rope.Pin(0, {0.0f, 2.0f, 0.0f});
        StepFor(rope, 6.0f);
        r.Near("hung by one end: its length", rope.Length(), 1.0f, 0.02f, "m");
        r.Near("... its end right under the held one", rope.Points().back().y, 1.0f, 0.03f, "m");
        r.Max("... and off to the side", std::abs(rope.Points().back().x), 0.03f, "m");
        float most = 0.0f;
        for (int i = 0; i < 60; ++i) rope.Step(kStep, {}), most = std::max(most, rope.FastestPoint());
        r.Max("... still: its fastest point over a second", most, 0.02f, "m/s");
        r.Near("... nothing put back", static_cast<float>(rope.Resets()), 0.0f, 0.0f);
    }

    // Held at both ends 0.8 m apart: it sags in the middle, evenly.
    {
        se::Rope rope;
        rope.Init(s, {{-0.4f, 2.0f, 0.0f}, {0.4f, 2.0f, 0.0f}});
        rope.Pin(0, {-0.4f, 2.0f, 0.0f});
        rope.Pin(15, {0.4f, 2.0f, 0.0f});
        StepFor(rope, 5.0f);
        const auto& p = rope.Points();
        r.Min("held at both ends: it sags", 2.0f - Lowest(rope), 0.2f, "m");
        r.Max("... evenly (the two halves' heights apart)", std::abs(p[4].y - p[11].y), 0.01f, "m");
        r.Max("... no piece stretched", rope.MaxStretch(), 0.01f);
    }

    // Laid over a bar like a strap over a shoulder, its ends held below on either side.
    {
        const std::vector<se::RopeCapsule> bar = {{{0.0f, 1.5f, -0.3f}, {0.0f, 1.5f, 0.3f}, 0.06f}};
        se::Rope rope;
        rope.Init(s, {{-0.2f, 1.2f, 0.0f}, {0.0f, 1.6f, 0.0f}, {0.2f, 1.2f, 0.0f}});
        rope.Pin(0, {-0.12f, 1.12f, 0.0f});
        rope.Pin(15, {0.12f, 1.12f, 0.0f});
        StepFor(rope, 4.0f, bar);
        r.Max("over a bar: no point inside it", rope.DeepestContact(), 0.002f, "m");
        r.Near("... resting on its top", Highest(rope), 1.5f + 0.06f + s.thickness, 0.01f, "m");
        float most = 0.0f;
        for (int i = 0; i < 60; ++i) rope.Step(kStep, bar), most = std::max(most, rope.FastestPoint());
        r.Max("... still on it", most, 0.02f, "m/s");
        // The bar swept sideways under it, a metre a second for a second: it slides along, not through.
        float deepest = 0.0f;
        std::vector<se::RopeCapsule> moving = bar;
        for (int i = 0; i < 60; ++i) {
            const float x = static_cast<float>(i + 1) * kStep;
            moving[0].a.x = moving[0].b.x = x;
            rope.Pin(0, {x - 0.12f, 1.12f, 0.0f});
            rope.Pin(15, {x + 0.12f, 1.12f, 0.0f});
            rope.Step(kStep, moving);
            deepest = std::max(deepest, rope.DeepestContact());
        }
        r.Max("... carried along with it: never inside", deepest, 0.005f, "m");
        r.Near("... still on top", Highest(rope), 1.5f + 0.06f + s.thickness, 0.02f, "m");
    }

    // A held end jumps half a metre in one step: it is taken there over the substeps (as many as
    // keep it within half a piece each), nothing flies off.
    {
        se::Rope rope;
        rope.Init(s, {{0.0f, 2.0f, 0.0f}, {0.0f, 1.0f, 0.0f}});
        rope.Pin(0, {0.0f, 2.0f, 0.0f});
        StepFor(rope, 1.0f);
        rope.Pin(0, {0.5f, 2.0f, 0.0f});
        rope.Step(kStep, {});
        r.Max("a held end jumped 0.5 m: no piece stretched over", rope.MaxStretch(), 0.25f);
        StepFor(rope, 4.0f);
        r.Near("... hanging under it again", rope.Points().back().x, 0.5f, 0.03f, "m");
        r.Near("... nothing put back", static_cast<float>(rope.Resets()), 0.0f, 0.0f);
    }

    // Teleported 50 m: same shape, no speed.
    {
        se::Rope rope;
        rope.Init(s, {{0.0f, 2.0f, 0.0f}, {0.0f, 1.0f, 0.0f}});
        rope.Pin(0, {0.0f, 2.0f, 0.0f});
        StepFor(rope, 2.0f);
        const glm::vec3 end = rope.Points().back();
        const glm::mat4 jump = glm::translate(glm::mat4(1.0f), glm::vec3(50.0f, 0.0f, -20.0f));
        rope.Teleport(jump);
        rope.Pin(0, {50.0f, 2.0f, -20.0f});
        rope.Step(kStep, {});
        r.Max("teleported 50 m: its end where it was, moved along", glm::distance(rope.Points().back(), end + glm::vec3(50.0f, 0.0f, -20.0f)), 0.005f, "m");
        r.Max("... and still", rope.FastestPoint(), 0.05f, "m/s");
    }

    // Worn in a frame that runs at 8 m/s and turns at 4 rad/s (a body sprinting round a corner):
    // carried with it, it stays on its bar, never inside it.
    {
        const glm::vec3 barA{0.0f, 1.5f, -0.3f}, barB{0.0f, 1.5f, 0.3f};
        se::Rope rope;
        rope.Init(s, {{-0.2f, 1.2f, 0.0f}, {0.0f, 1.6f, 0.0f}, {0.2f, 1.2f, 0.0f}});
        glm::mat4 frame(1.0f);
        auto      place = [&](const glm::mat4& f) {
            rope.Pin(0, glm::vec3(f * glm::vec4(-0.12f, 1.12f, 0.0f, 1.0f)));
            rope.Pin(15, glm::vec3(f * glm::vec4(0.12f, 1.12f, 0.0f, 1.0f)));
            return std::vector<se::RopeCapsule>{{glm::vec3(f * glm::vec4(barA, 1.0f)), glm::vec3(f * glm::vec4(barB, 1.0f)), 0.06f}};
        };
        StepFor(rope, 3.0f, place(frame));
        float deepest = 0.0f, offTop = 0.0f;
        for (int i = 0; i < 180; ++i) {
            const glm::mat4 next  = glm::rotate(glm::translate(frame, glm::vec3(0.0f, 0.0f, 8.0f * kStep)), 4.0f * kStep, glm::vec3(0.0f, 1.0f, 0.0f));
            const glm::mat4 delta = next * glm::inverse(frame);
            rope.Carry(delta, 0.8f);
            frame = next;
            rope.Step(kStep, place(frame));
            deepest = std::max(deepest, rope.DeepestContact());
            // The top of the rope in the frame's own terms.
            float top = -1e9f;
            for (const glm::vec3& p : rope.Points()) top = std::max(top, glm::vec3(glm::inverse(frame) * glm::vec4(p, 1.0f)).y);
            offTop = std::max(offTop, std::abs(top - (1.5f + 0.06f + s.thickness)));
        }
        r.Max("worn running and turning: never inside its bar", deepest, 0.005f, "m");
        r.Max("... its top on the bar's", offTop, 0.03f, "m");
        r.Near("... nothing put back", static_cast<float>(rope.Resets()), 0.0f, 0.0f);
    }

    // A held point sent to nowhere (not a number): put back at once, and well again once held right.
    {
        se::Rope rope;
        rope.Init(s, {{0.0f, 2.0f, 0.0f}, {0.0f, 1.0f, 0.0f}});
        rope.Pin(0, {0.0f, 2.0f, 0.0f});
        StepFor(rope, 1.0f);
        const float nan = std::numeric_limits<float>::quiet_NaN();
        rope.Pin(0, {nan, 2.0f, 0.0f});
        rope.Step(kStep, {});
        r.True("held at no number: every point a number again", AllFinite(rope));
        r.Min("... put back", static_cast<float>(rope.Resets()), 1.0f);
        rope.Pin(0, {0.0f, 2.0f, 0.0f});
        StepFor(rope, 3.0f);
        r.Near("... held right again: hanging under it", rope.Points().back().y, 1.0f, 0.03f, "m");
    }

    // A leash: the middle point pulled far off stays within its reach of where it belongs.
    {
        se::Rope rope;
        rope.Init(s, {{0.0f, 2.0f, 0.0f}, {1.0f, 2.0f, 0.0f}});
        rope.Pin(0, {0.0f, 2.0f, 0.0f});
        rope.Tether(8, {0.53f, 2.0f, 0.0f}, 0.05f);
        StepFor(rope, 3.0f);
        // (The leash gives way to the length on the last pass of a step: a millimetre or two.)
        r.Max("leashed: the middle within 5 cm of its place", glm::distance(rope.Points()[8], {0.53f, 2.0f, 0.0f}), 0.052f, "m");
    }

    // A hook: held at both ends, the rope goes over it (a strap over a shoulder) and slides through
    // as one end is taken round under it, without stretching and without leaving it.
    {
        se::RopeSettings slack = s;
        slack.length           = 1.6f;  // the swung end is at most 0.76 m from the hook: 1.26 m needed
        se::Rope rope;
        rope.Init(slack, {{-0.3f, 1.2f, 0.0f}, {0.0f, 1.6f, 0.0f}, {0.3f, 1.2f, 0.0f}});
        rope.Pin(0, {-0.3f, 1.2f, 0.0f});
        rope.Pin(15, {0.3f, 1.2f, 0.0f});
        float off = 0.0f, stretch = 0.0f;
        for (int i = 0; i < 180; ++i) {
            const float a = 3.0f * static_cast<float>(i) / 180.0f;  // the right end swung round and down, a metre a second
            rope.Pin(15, {0.3f * std::cos(a), 1.2f - 0.3f * std::sin(a), 0.3f * std::sin(a)});
            rope.ClearHooks();
            rope.Hook({0.0f, 1.6f, 0.0f}, 0.02f);
            rope.Step(kStep, {});
            stretch = std::max(stretch, rope.MaxStretch());
            float nearest = 9.0f;
            for (int k = 0; k + 1 < rope.Count(); ++k) {
                const glm::vec3 a0 = rope.Points()[static_cast<size_t>(k)], a1 = rope.Points()[static_cast<size_t>(k + 1)];
                const glm::vec3 ab = a1 - a0;
                const float     u  = std::clamp(glm::dot(glm::vec3(0.0f, 1.6f, 0.0f) - a0, ab) / std::max(glm::dot(ab, ab), 1e-12f), 0.0f, 1.0f);
                nearest            = std::min(nearest, glm::distance(a0 + ab * u, glm::vec3(0.0f, 1.6f, 0.0f)));
            }
            if (i > 10) off = std::max(off, nearest);
        }
        r.Max("over a hook: off it at most", off, 0.03f, "m");
        r.Max("... no piece stretched over", stretch, 0.08f);
        r.True("... nothing put back", rope.Resets() == 0);
    }

    // What it costs: 16 points, 4 substeps, 6 passes, 10 capsules.
    {
        std::vector<se::RopeCapsule> body;
        for (int i = 0; i < 10; ++i) body.push_back({{-0.3f + 0.06f * i, 1.0f, -0.2f}, {-0.3f + 0.06f * i, 1.0f, 0.2f}, 0.05f});
        se::Rope rope;
        rope.Init(s, {{-0.5f, 1.3f, 0.0f}, {0.5f, 1.3f, 0.0f}});
        rope.Pin(0, {-0.5f, 1.3f, 0.0f});
        rope.Pin(15, {0.5f, 1.3f, 0.0f});
        const auto t0 = std::chrono::steady_clock::now();
        const int  n  = 2000;
        for (int i = 0; i < n; ++i) rope.Step(kStep, body);
        const float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count() / n;
        r.Info("a step of the rope", ms * 1000.0f, "us");
        r.Max("a step of the rope (16 points, 10 capsules)", ms, 0.05f, "ms");
    }
}

}  // namespace

std::vector<kit::Scenario> RopeScenarios() { return {{"rope_physics", RopePhysics}}; }
