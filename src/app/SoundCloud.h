#pragma once
/**
 * SoundCloud - the baked acoustics (world/SoundField) drawn as a cloud over the level, to see what
 * the bake found the way the light bake's probes are looked at: soft puffs round each probe, more
 * of them, thicker and warmer in colour where the value there is higher (blue low, red high).
 *
 *   Source   how loud a sound made at the player (or at a pinned point) is at each place, dB
 *            against the sound 1 m off: straight where it is seen, round the corners (the low end
 *            more than the top) and through the walls (Field::Spread)
 *   Reverb   how loud each place's own reverberation is: its late energy (after 80 ms) against
 *            the sound 1 m off, dB
 *   Decay    how long each place rings, T60 (s)
 *   Closed   how shut in each place is: 1 less its open sky
 *
 * Only the probes round the eye are drawn; a puff whose probe does not see it (through a wall, a
 * floor) is never drawn. LOCO_SOUND_CLOUD=source|reverb|decay|closed starts with it on.
 */

#include <cstdint>
#include <functional>
#include <vector>

#include <engine/audio/AcousticField.h>
#include "engine/renderer/SceneRenderer.h"

#include "core/Math.h"

namespace loco {

class Simulation;
class SoundField;

class SoundCloud {
   public:
    enum class Mode : int { Off, Source, Reverb, Decay, Closed, Count };
    static const char* Name(Mode mode);
    static const char* Unit(Mode mode);
    // The values a mode is drawn thinnest and thickest at, to start with.
    static void Range(Mode mode, float& lo, float& hi);
    // The colour of 0..1 (0 the lowest drawn).
    static glm::vec3 Heat(float t);

    struct Settings {
        Mode      mode    = Mode::Off;
        int       band    = se::acoustics::kMid;  // 0 low (250 Hz), 1 middle (1 kHz), 2 high (5 kHz)
        float     lo      = -60.0f, hi = 0.0f;    // drawn thinnest .. thickest (the mode's unit)
        float     density = 1.0f;                 // how thick the whole cloud is drawn
        float     radius  = 60.0f;                // m round the eye
        bool      pinned  = false;                // Source: the sound stays where it was pinned
        glm::vec3 pin{0.0f};
    } settings;
    void SetMode(Mode mode);

    // Each frame: what to draw round `eye`; the sound's spread worked out again when it moved
    // (`source`: where it is made, unless pinned).
    void Update(const SoundField& field, Simulation& sim, const glm::vec3& source, const glm::vec3& eye);
    // The puffs, added to `out`.
    void Fill(std::vector<se::SceneRenderer::ParticleData>& out) const;

    struct Stats {
        int       probes = 0, puffs = 0, reached = 0;
        float     spreadMs = 0.0f;  // the last spread
        float     min = 0.0f, max = 0.0f;  // of the values round the eye
        glm::vec3 from{0.0f};      // where the drawn sound is made
    };
    const Stats& GetStats() const { return stats_; }
    // The value at each probe (the mode's unit), as last worked out; the tests read it.
    const std::vector<float>& Values() const { return value_; }

    static constexpr int kPuffs = 6;  // round each probe at most

   private:
    uint64_t                                    key_  = 0;
    Mode                                        mode_ = Mode::Off;
    int                                         band_ = -1;
    se::acoustics::RayFn                        ray_;
    std::vector<uint8_t>                        seen_;  // a probe's puffs: bit k, puff k in sight of it; 0x80, looked at
    std::vector<float>                          value_;
    glm::vec3                                   spreadAt_{1e9f};
    std::vector<se::SceneRenderer::ParticleData> puffs_;
    Stats                                       stats_;
};

}  // namespace loco
