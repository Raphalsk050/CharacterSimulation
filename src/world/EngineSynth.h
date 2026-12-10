#pragma once
/**
 * EngineSynth - A car engine's sound, made and not recorded.
 *
 * An engine is a row of exhaust pulses, one per firing, ringing in the pipe and the body of the
 * car. The pipe and the body do not change with the revs: their resonances stay where they are
 * while the pulses come faster. A single loop played faster or slower moves those resonances with
 * the pitch, which is what a toy sounds like. So each kind of engine gets a loop made at each of a
 * handful of speeds (kEngineRpm), and the loudspeaker plays the two nearest, each bent only a
 * little (app/Audio.cpp).
 *
 * Every loop is one second of 48 kHz mono in -1..1 that joins on to itself.
 */

#include <cstdint>
#include <vector>

namespace loco {

enum class EngineKind : uint8_t { Four, Six, Eight, Diesel, Count };

constexpr int   kEngineRate   = 48000;
constexpr int   kEngineLoops  = 6;
// (whole numbers of turns of the crank pair in the second: the loop joins)
constexpr float kEngineRpm[kEngineLoops] = {840.0f, 1440.0f, 2280.0f, 3480.0f, 5040.0f, 7080.0f};

int   EngineCylinders(EngineKind kind);
// Firings a second at those revs (four-stroke: each cylinder fires every other turn).
float EngineFiringHz(EngineKind kind, float rpm);

std::vector<float> MakeEngineLoop(EngineKind kind, float rpm, uint32_t seed);

// Tyres rolling on tarmac and the air going by: a second of noise that joins, low and dull.
std::vector<float> MakeRollLoop(uint32_t seed);

// Which two loops to play at these revs, and how: `a` is the lower one, `mix` 0 is all `a`.
struct EngineBlend {
    int   a = 0, b = 0;
    float mix = 0.0f, pitchA = 1.0f, pitchB = 1.0f;
};
EngineBlend BlendEngine(float rpm);

}  // namespace loco
