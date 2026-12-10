#include "world/EngineSynth.h"

#include <algorithm>
#include <cmath>

namespace loco {

namespace {

constexpr float kPi2 = 6.28318530718f;

struct Rand {
    uint32_t s;
    float    Next() {
        s ^= s << 13, s ^= s >> 17, s ^= s << 5;
        return static_cast<float>(s & 0xffffffu) / 16777216.0f;
    }
    float Signed() { return Next() * 2.0f - 1.0f; }
};

// A resonance: a two-pole band-pass at `hz`, `q` wide.
struct Ring {
    float b0 = 0, a1 = 0, a2 = 0, x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    Ring(float hz, float q) {
        const float w = kPi2 * hz / kEngineRate, alpha = std::sin(w) / (2.0f * q), a0 = 1.0f + alpha;
        b0 = alpha / a0, a1 = -2.0f * std::cos(w) / a0, a2 = (1.0f - alpha) / a0;
    }
    float Step(float x) {
        const float y = b0 * (x - x2) - a1 * y1 - a2 * y2;
        x2 = x1, x1 = x, y2 = y1, y1 = y;
        return y;
    }
};

struct OnePole {
    float k, y = 0.0f;
    explicit OnePole(float hz) : k(1.0f - std::exp(-kPi2 * hz / kEngineRate)) {}
    float Low(float x) { return y += k * (x - y); }
};

// What makes one engine not another: how many cylinders, how evenly their pulses reach the pipe
// (a V8 with a cross-plane crank sends them two and two: its burble), where the pipe and the body
// ring, how much of it is mechanical clatter.
struct Voice {
    int         cylinders;
    const float* pattern;  // each firing's strength, over the two turns
    float       ring[3], ringQ[3], ringGain[3];
    float       pulse;    // how long a pulse lasts, as a part of the time between two
    float       hiss;     // the rush of gas in each pulse
    float       clatter;  // injectors and valve gear: a tick with each firing
    float       top;      // Hz over which it has little
};

const float kFour[]   = {1.00f, 0.90f, 0.96f, 0.87f};
const float kSix[]    = {1.00f, 0.80f, 0.92f, 0.97f, 0.78f, 0.90f};
const float kEight[]  = {1.00f, 0.55f, 0.88f, 0.50f, 0.97f, 0.62f, 0.85f, 0.48f};
const float kDiesel[] = {1.00f, 0.86f, 0.94f, 0.82f, 0.97f, 0.88f};

const Voice kVoices[static_cast<int>(EngineKind::Count)] = {
    {4, kFour, {115.0f, 390.0f, 980.0f}, {2.2f, 2.6f, 2.0f}, {1.0f, 0.95f, 0.60f}, 0.34f, 0.22f, 0.10f, 4200.0f},
    {6, kSix, {96.0f, 310.0f, 800.0f}, {2.4f, 2.4f, 2.0f}, {1.0f, 0.60f, 0.26f}, 0.38f, 0.20f, 0.07f, 3800.0f},
    {8, kEight, {72.0f, 225.0f, 640.0f}, {2.8f, 2.4f, 1.8f}, {1.0f, 0.70f, 0.24f}, 0.42f, 0.26f, 0.05f, 3400.0f},
    {6, kDiesel, {62.0f, 185.0f, 520.0f}, {3.0f, 2.6f, 2.0f}, {1.0f, 0.62f, 0.30f}, 0.30f, 0.16f, 0.80f, 3000.0f},
};

void Normalise(std::vector<float>& x, float peak) {
    float most = 1e-6f;
    for (float v : x) most = std::max(most, std::abs(v));
    for (float& v : x) v *= peak / most;
}

}  // namespace

int EngineCylinders(EngineKind kind) { return kVoices[static_cast<int>(kind)].cylinders; }

float EngineFiringHz(EngineKind kind, float rpm) { return rpm / 120.0f * static_cast<float>(EngineCylinders(kind)); }

std::vector<float> MakeEngineLoop(EngineKind kind, float rpm, uint32_t seed) {
    const Voice& v = kVoices[static_cast<int>(kind)];
    const int    n = kEngineRate;
    Rand         dice{seed * 2654435761u + 977u};
    // The pulses, as the gas leaves the cylinders: a sharp rise and a fall, a rush of noise with
    // it. No two firings are quite alike; which is which is thrown once for the whole second.
    const float        fireHz = EngineFiringHz(kind, rpm), gap = static_cast<float>(n) / fireHz;
    const int          fires  = static_cast<int>(std::lround(fireHz));
    // (A pulse is as long as the valve is open, but never longer than the gas takes to leave: at
    // idle the pulses are short and far apart, which is why an idle is heard as separate beats.)
    const float        len    = std::clamp(v.pulse * gap, 0.0012f * n, 0.0045f * n);
    std::vector<float> src(static_cast<size_t>(n), 0.0f), tick(static_cast<size_t>(n), 0.0f);
    for (int f = 0; f < fires; ++f) {
        const float strength = v.pattern[f % v.cylinders] * (1.0f + 0.07f * dice.Signed());
        const float at       = (static_cast<float>(f) + 0.03f * dice.Signed()) * gap;
        const int   i0       = static_cast<int>(std::floor(at)), count = static_cast<int>(len * 3.0f);
        for (int k = 0; k < count; ++k) {
            const float t = (static_cast<float>(k) + static_cast<float>(i0) - at) / len;
            if (t < 0.0f) continue;
            const float shape = t < 0.12f ? t / 0.12f : std::exp(-(t - 0.12f) * 3.2f);
            const size_t i    = static_cast<size_t>(((i0 + k) % n + n) % n);
            src[i] += strength * shape * (1.0f + v.hiss * 2.0f * dice.Signed());
            // The tick is over in a third of a millisecond.
            if (k < 16) tick[i] += strength * dice.Signed() * (1.0f - static_cast<float>(k) / 16.0f);
        }
    }
    // The pulses lose their steady part (a pipe passes no standing pressure), then ring. Twice
    // round, the second time kept: by then the filters are where the end of the second leaves
    // them, and the loop joins.
    Ring    rings[3] = {Ring(v.ring[0], v.ringQ[0]), Ring(v.ring[1], v.ringQ[1]), Ring(v.ring[2], v.ringQ[2])};
    Ring    tickRing(2300.0f, 1.2f);
    OnePole top(v.top), dc(25.0f);
    std::vector<float> out(static_cast<size_t>(n), 0.0f);
    // (More of the mechanical noise and of the top the faster it turns.)
    const float fast = std::clamp((rpm - 800.0f) / 5000.0f, 0.0f, 1.0f);
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < n; ++i) {
            const float x = src[static_cast<size_t>(i)] - dc.Low(src[static_cast<size_t>(i)]);
            float       y = 0.12f * x;
            for (int k = 0; k < 3; ++k) y += v.ringGain[k] * (k == 2 ? 0.7f + 0.5f * fast : 1.0f) * 3.0f * rings[k].Step(x);
            y += v.clatter * (0.6f + 0.6f * fast) * 1.5f * tickRing.Step(tick[static_cast<size_t>(i)]);
            out[static_cast<size_t>(i)] = top.Low(y);
        }
    }
    Normalise(out, 0.9f);
    return out;
}

std::vector<float> MakeRollLoop(uint32_t seed) {
    const int          n = kEngineRate;
    Rand               dice{seed * 2246822519u + 31u};
    std::vector<float> noise(static_cast<size_t>(n)), out(static_cast<size_t>(n), 0.0f);
    for (float& v : noise) v = dice.Signed();
    Ring    road(420.0f, 0.7f), hum(160.0f, 1.4f);
    OnePole top(1800.0f);
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < n; ++i) {
            const float x = noise[static_cast<size_t>(i)];
            out[static_cast<size_t>(i)] = top.Low(road.Step(x) + 0.7f * hum.Step(x));
        }
    }
    Normalise(out, 0.8f);
    return out;
}

EngineBlend BlendEngine(float rpm) {
    EngineBlend b;
    rpm = std::clamp(rpm, 500.0f, 9000.0f);
    int lo = 0;
    while (lo < kEngineLoops - 2 && rpm > kEngineRpm[lo + 1]) ++lo;
    b.a      = lo;
    b.b      = lo + 1;
    b.mix    = std::clamp((rpm - kEngineRpm[lo]) / (kEngineRpm[lo + 1] - kEngineRpm[lo]), 0.0f, 1.0f);
    b.pitchA = rpm / kEngineRpm[b.a];
    b.pitchB = rpm / kEngineRpm[b.b];
    return b;
}

}  // namespace loco
