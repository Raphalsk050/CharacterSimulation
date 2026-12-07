// Camera (camera/ThirdPersonCamera.cpp): held by hand.
//   e2e   camera_motion     standing, walking, running, sprinting, aiming (standing and walking),
//                           with it off: how far the view drifts and how fast, how far the camera
//                           dips with the steps; a drop of 1.2 m: the dip on landing and back; in
//                           a car: none of it (the car's own tremble only)
#include <algorithm>
#include <cmath>
#include <cstdio>

#include "TestKit.h"

using namespace kit;
using namespace loco;

namespace {

struct Held {
    float sway = 0.0f, swaySpeed = 0.0f;  // deg off yaw/pitch at most, deg/s at most
    float bobLo = 1.0f, bobHi = -1.0f, side = 0.0f, bobSpeed = 0.0f;  // m up and down, m sideways, m/s
    float speed = 0.0f;                    // the body's, m/s on average
    int   n     = 0;
    float prevYaw = 0.0f, prevPitch = 0.0f, prevBob = 0.0f;
    void  Sample(const ThirdPersonCamera& cam, const Character& p) {
        const float y = Degrees(cam.SwayYaw()), x = Degrees(cam.SwayPitch()), b = cam.Bob().y;
        sway          = std::max(sway, std::max(std::abs(y), std::abs(x)));
        if (n > 0) {
            swaySpeed = std::max(swaySpeed, std::hypot(y - prevYaw, x - prevPitch) / kDt);
            bobSpeed  = std::max(bobSpeed, std::abs(b - prevBob) / kDt);
        }
        bobLo = std::min(bobLo, b);
        bobHi = std::max(bobHi, b);
        side  = std::max(side, std::abs(cam.Bob().x));
        speed += glm::length(Flatten(p.Velocity()));
        prevYaw = y, prevPitch = x, prevBob = b;
        ++n;
    }
    float Bob() const { return n ? bobHi - bobLo : 0.0f; }
};

void Motion(Simulation& sim, Report& r) {
    struct Case {
        const char* name;
        float       forward;
        bool        walk, sprint, aim, off;
        float       swayLo, swayHi, bobLo, bobHi;  // deg, m (up and down)
    };
    const Case cases[] = {
        {"standing", 0.0f, false, false, false, false, 0.04f, 0.15f, 0.0f, 0.001f},
        {"walking", 1.0f, true, false, false, false, 0.08f, 0.30f, 0.003f, 0.012f},
        {"running", 1.0f, false, false, false, false, 0.15f, 0.50f, 0.008f, 0.025f},
        {"sprinting", 1.0f, false, true, false, false, 0.15f, 0.50f, 0.012f, 0.035f},
        {"aiming, standing", 0.0f, false, false, true, false, 0.0f, 0.04f, 0.0f, 0.001f},
        {"aiming, walking", 1.0f, true, false, true, false, 0.0f, 0.04f, 0.0f, 0.008f},
        {"running, motion off", 1.0f, false, false, false, true, 0.0f, 0.0f, 0.0f, 0.0f},
    };
    for (const Case& k : cases) {
        r.prefix = k.name;
        sim.Reset();
        sim.TeleportPlayerTo("track");
        ThirdPersonCamera& cam = sim.Camera();
        cam.tuning.motion      = !k.off;
        Character& p           = sim.Player();
        if (k.aim) sim.GiveWeapon(p, WeaponModel::Rifle, true);
        auto controls = [&](float) {
            PlayerControls c = Move(k.forward);
            c.walk           = k.walk;
            c.sprint         = k.sprint;
            c.aim            = k.aim;
            return c;
        };
        Run(sim, 1.5f, controls);
        Held h;
        Run(sim, 4.0f, controls, nullptr, [&](float) { h.Sample(cam, p); });
        cam.tuning.motion = true;
        std::printf("##   %-20s %.2f m/s: drift %.3f deg at most, %.2f deg/s | steps: %.1f mm up and down, %.1f mm sideways, %.3f m/s\n", k.name, h.speed / static_cast<float>(std::max(h.n, 1)), h.sway,
                    h.swaySpeed, h.Bob() * 1000.0f, h.side * 1000.0f, h.bobSpeed);
        if (k.off) {
            r.Max("no drift", h.sway, 1e-4f, "deg");
            r.Max("no steps", h.Bob() + h.side, 1e-5f, "m");
            continue;
        }
        r.Min("the view drifts", h.sway, k.swayLo, "deg");
        r.Max("... no more than", h.sway, k.swayHi, "deg");
        r.Max("... slowly", h.swaySpeed, 2.0f, "deg/s");
        r.Min("the steps dip it", h.Bob(), k.bobLo, "m");
        r.Max("... no more than", h.Bob(), k.bobHi, "m");
        r.Max("... sideways no more than", h.side, 0.5f * k.bobHi + 1e-4f, "m");
        // (A dip of b at n steps a second moves at most pi b n: 26 mm at a sprint's 3.9 is 0.32 m/s.)
        r.Max("... smoothly", h.bobSpeed, 0.4f, "m/s");
    }

    // A drop of 1.2 m: the view tips down on landing, and back.
    r.prefix = "a drop of 1.2 m";
    sim.Reset();
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.4f, nullptr);
    {
        Character&         p   = sim.Player();
        ThirdPersonCamera& cam = sim.Camera();
        sim.TeleportPlayer(p.Position() + kUp * 1.2f, p.Yaw());
        float landed = -1.0f, dip = 0.0f, back = -1.0f, before = 0.0f;
        bool  air    = false;
        Run(sim, 2.5f, nullptr, nullptr, [&](float t) {
            const bool down = p.Mover().Grounded();
            air |= !down;
            if (air && down && landed < 0.0f) landed = t, before = Degrees(cam.SwayPitch());
            if (landed < 0.0f) return;
            // (The drift goes on meanwhile: the dip is what the landing adds to it, near enough.)
            dip = std::min(dip, Degrees(cam.SwayPitch()) - before);
            if (back < 0.0f && t - landed > 0.1f && std::abs(Degrees(cam.SwayPitch()) - before) < 0.15f) back = t - landed;
        });
        std::printf("##   %-20s landed at %.2f s, the view tipped down %.2f deg, back in %.2f s\n", r.prefix.c_str(), landed, -dip, back);
        r.True("landed", landed > 0.0f);
        r.Min("the view tipped down", -dip, 0.8f, "deg");
        r.Max("... no more than", -dip, 2.3f, "deg");
        r.Max("... back in", back < 0.0f ? 9.0f : back, 0.8f, "s");
    }

    // In a car: the camera's own motion stays out (the car's tremble is the car's).
    r.prefix = "in a car";
    {
        ThirdPersonCamera cam;
        cam.Reset({0.0f, 0.0f, 0.0f}, 0.0f);
        CameraTarget t;
        t.vehicle      = true;
        t.vehicleSpeed = 20.0f;
        t.velocity     = {0.0f, 0.0f, 20.0f};
        Held h;
        for (int i = 0; i < 240; ++i) {
            t.feet += t.velocity * kDt;
            cam.Update(t, 0.0f, 0.0f, sim.Physics(), kDt);
            h.Sample(cam, sim.Player());
        }
        r.Max("no drift", h.sway, 1e-4f, "deg");
        r.Max("no steps", h.Bob() + h.side, 1e-5f, "m");
    }
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> CameraScenarios() {
    return {
        {"camera_motion", Motion},
    };
}
