#pragma once
// Tracers - The thread of smoke a round leaves along the whole of its way: from the muzzle to where
// it ended, through whatever it went through on the way (each leg its own straight line). Each part
// of it is there from the moment the round passes it, spreads and rises a little as it ages and
// thins away over the trail's life, the part nearest the muzzle first; the round itself is the pale
// streak at the head (what a shutter open a sixtieth of a second has of it). Grey, never red: a
// tracer round's thread is only thicker and lasts longer. Drawn as particles by the engine
// (SceneRenderer::kParticleTrail pieces, kParticleTracer for the head).

#include <engine/renderer/SceneRenderer.h>

#include <glm.hpp>
#include <vector>

namespace loco {

class Tracers {
   public:
    static constexpr float  kStarts   = 1.2f;          // m from the muzzle: nothing of it nearer (the flash is there)
    static constexpr float  kShutter  = 1.0f / 60.0f;  // s of the round's way in its head streak
    static constexpr float  kPiece    = 2.0f;          // m of trail in one drawn piece (longer on a very long way)
    static constexpr int    kMostPieces = 48;          // pieces a trail is drawn with at most
    static constexpr size_t kMost     = 128;           // trails at once: past this the oldest goes
    static constexpr float  kLife     = 0.7f;          // s an ordinary round's trail takes to thin away (plus the round's flight)
    static constexpr float  kTracerLife = 1.2f;        // ... and a tracer round's (its compound smokes on)
    static constexpr float  kRise     = 0.06f;         // m/s the smoke drifts up as it ages
    static constexpr float  kSpread   = 0.10f;         // m its half width grows by over its life

    struct Trail {
        std::vector<glm::vec3> points;  // the muzzle, then each place it went into or came out of something, then where it ended
        std::vector<float>     at;      // m along the way to each point
        float speed = 400.0f, age = 0.0f, life = kLife;
        bool  tracer = false;
        float Length() const { return at.empty() ? 0.0f : at.back(); }
        float Flight() const { return Length() / speed; }  // s the round took to its end
        float Gone() const { return 2.0f * Flight() + life; } // s from the shot until the last of it has faded
        glm::vec3 Along(float s) const;                     // the point s m along the way
    };

    // A round's way, at its speed (m/s). `tracer`: a tracer round (a brighter head, a thicker thread that lasts).
    // Ways shorter than kStarts + 0.3 m are not drawn (point blank: there is nothing to see).
    void Add(const std::vector<glm::vec3>& path, float speed, bool tracer);
    void Update(float dt);
    void Fill(std::vector<se::SceneRenderer::ParticleData>& out) const;
    void Clear() { trails_.clear(); }

    const std::vector<Trail>& Trails() const { return trails_; }
    // How bright the trail is s m along its way now (0: not reached yet, faded, or nearer the
    // muzzle than kStarts; 1: the round has just passed).
    static float Strength(const Trail& t, float s);
    // The pieces Fill would give for one trail (head streak not counted).
    static int   Pieces(const Trail& t);

   private:
    std::vector<Trail> trails_;
};

}  // namespace loco
