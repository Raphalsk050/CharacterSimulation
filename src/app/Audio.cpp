// The loudspeaker (see Audio.h), on the engine's sound (se::AudioSystem, OpenAL Soft underneath).
#include "app/Audio.h"

#include "world/EngineSynth.h"

#include <engine/audio/Acoustics.h>
#include <engine/audio/Audio.h>
#include <engine/audio/AudioManager.h>
#include <engine/audio/AudioSystem.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <filesystem>

namespace loco {

namespace {

constexpr int kVoices  = 46;  // sounds at once, besides the cars
constexpr int kEngines = 6;   // cars heard at once (four voices each: two of the engine, tyres sliding, tyres rolling)
// What a recording of a kind has nothing of under it (Hz): there the packs hold a microphone's
// rumble, that outlasts the sound and is heard as a hum at its end (2026-12-07: the last 0.1 s of a
// concrete step 86% under 70 Hz, its body 1.6%; cloth 15 to 77% under 150 Hz). 0: kept as it is.
constexpr float kStepFloorHz  = 80.0f;   // a shoe on the ground: its body is over this
constexpr float kLandFloorHz  = 50.0f;   // a body's weight coming down: lower
constexpr float kClothFloorHz = 150.0f;  // a cloth rustle
constexpr int kRate    = 48000;
// The cars' loops hold their voices: a shot never takes the engine from under a car.
constexpr int kLoopPriority = 10;

struct Dice {
    uint32_t seed = 2463534242u;
    float    Next() {
        seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5;
        return static_cast<float>(seed & 0xffffffu) / 16777216.0f;
    }
};

se::PcmData Store(const std::vector<float>& x, float peak = 0.9f) {
    float most = 1e-6f;
    for (float v : x) most = std::max(most, std::abs(v));
    se::PcmData out;
    out.channels   = 1;
    out.sampleRate = kRate;
    out.samples.resize(x.size());
    for (size_t i = 0; i < x.size(); ++i) out.samples[i] = static_cast<int16_t>(std::lround(std::clamp(x[i] / most * peak, -1.0f, 1.0f) * 32767.0f));
    return out;
}

// Tyres sliding: a second that joins on to itself.
se::PcmData MakeSkid(Dice& dice) {
    const int          n = kRate;
    std::vector<float> x(static_cast<size_t>(n), 0.0f);
    const float        w = kTwoPi / static_cast<float>(n);
    for (float hz : {1090.0f, 1370.0f, 1655.0f}) {
        const float amp = 0.5f + 0.5f * dice.Next(), phase = kTwoPi * dice.Next(), waver = 5.0f + std::floor(3.0f * dice.Next());
        for (int i = 0; i < n; ++i) {
            const float t = static_cast<float>(i);
            x[static_cast<size_t>(i)] += amp * (0.7f + 0.3f * std::sin(w * 3.0f * t + phase)) * std::sin(w * hz * t + 2.2f * std::sin(w * waver * t) + phase);
        }
    }
    for (int k = 0; k < 220; ++k) {
        const float hz = std::floor(500.0f + 3000.0f * dice.Next()), phase = kTwoPi * dice.Next();
        for (int i = 0; i < n; ++i) x[static_cast<size_t>(i)] += 0.07f * std::sin(w * hz * static_cast<float>(i) + phase);
    }
    return Store(x, 0.7f);
}

// A car's body taking a knock: a thump, sheet metal ringing in a handful of its own frequencies
// and going quiet in a quarter of a second, and bits coming to rest after.
se::PcmData MakeCrash(Dice& dice) {
    const int          n = static_cast<int>(kRate * 0.9f);
    std::vector<float> x(static_cast<size_t>(n), 0.0f);
    float              low = 0.0f;
    for (int i = 0; i < n; ++i) {
        const float t = static_cast<float>(i) / kRate;
        low += ((dice.Next() * 2.0f - 1.0f) - low) * 0.12f;  // (noise with its top taken off)
        x[static_cast<size_t>(i)] = low * 2.4f * std::exp(-t / 0.06f) + (dice.Next() * 2.0f - 1.0f) * 0.5f * std::exp(-t / 0.018f);
    }
    for (int k = 0; k < 9; ++k) {
        const float hz = 170.0f * std::pow(18.0f, dice.Next()), amp = 0.5f * (0.4f + dice.Next()) / std::sqrt(hz / 170.0f), decay = 0.05f + 0.22f * dice.Next(), phase = kTwoPi * dice.Next();
        for (int i = 0; i < n; ++i) {
            const float t = static_cast<float>(i) / kRate;
            x[static_cast<size_t>(i)] += amp * std::exp(-t / decay) * std::sin(kTwoPi * hz * t + phase);
        }
    }
    for (int k = 0; k < 14; ++k) {
        const int   at = static_cast<int>((0.08f + 0.7f * dice.Next() * dice.Next()) * kRate);
        const float hz = 2600.0f + 5200.0f * dice.Next(), amp = 0.16f * dice.Next();
        for (int i = at; i < n && i < at + 1400; ++i) {
            const float t = static_cast<float>(i - at) / kRate;
            x[static_cast<size_t>(i)] += amp * std::exp(-t / 0.004f) * std::sin(kTwoPi * hz * t);
        }
    }
    return Store(x);
}

// ---- Water ----------------------------------------------------------------------------------------
// A bubble rings at its own note as it is born (Minnaert: 3.26 m/s over its radius, 650 Hz for one
// 5 mm across), dies away in a few dozen of its own cycles and rises in pitch as it goes up. A drop
// falling on water makes one. `rise`: how much its note goes up, a second.
void AddBubble(std::vector<float>& x, int at, float hz, float amp, float rise) {
    const float tau = 4.5f / hz;  // s (a Q of about 14)
    const int   n   = std::min(static_cast<int>(tau * 6.0f * kRate), static_cast<int>(x.size()) - at);
    float       phase = 0.0f;
    for (int i = 0; i < n; ++i) {
        const float t = static_cast<float>(i) / kRate;
        phase += kTwoPi * hz * (1.0f + rise * t) / kRate;
        x[static_cast<size_t>(at + i)] += amp * std::exp(-t / tau) * std::sin(phase);
    }
}

// A short tick of noise (a drop striking, the surface slapped), its top taken off above `top` Hz.
void AddTick(std::vector<float>& x, int at, float amp, float length, float top, Dice& dice) {
    const float k  = 1.0f - std::exp(-kTwoPi * top / kRate);
    const int   n  = std::min(static_cast<int>(length * 5.0f * kRate), static_cast<int>(x.size()) - at);
    float       lp = 0.0f;
    for (int i = 0; i < n; ++i) {
        const float t = static_cast<float>(i) / kRate;
        lp += ((dice.Next() * 2.0f - 1.0f) - lp) * k;
        x[static_cast<size_t>(at + i)] += amp * lp * std::exp(-t / length);
    }
}

// Something going into the water. The slap of the surface struck; the hole it opened closing on
// itself (for a body a deep thump falling in pitch, for a small thing a "plunk" going up); for a
// body the rush of the water thrown aside; then the spray coming back down, hundreds of drops,
// each a tick and often a little bubble's chirp, most of them a moment after.
se::PcmData MakeSplash(bool big, Dice& dice) {
    const int          n = static_cast<int>(kRate * (big ? 2.2f : 0.9f));
    std::vector<float> x(static_cast<size_t>(n), 0.0f);
    AddTick(x, 0, big ? 1.6f : 1.1f, big ? 0.012f : 0.006f, big ? 2500.0f : 4500.0f, dice);
    {
        const float hz  = big ? 70.0f : 380.0f + 300.0f * dice.Next();
        const float tau = big ? 0.12f : 0.025f;
        const int   at  = static_cast<int>((big ? 0.09f : 0.04f) * kRate);
        float       phase = 0.0f;
        for (int i = 0; at + i < n && i < static_cast<int>(tau * 7.0f * kRate); ++i) {
            const float t = static_cast<float>(i) / kRate;
            phase += kTwoPi * hz * (big ? 1.0f - 0.3f * std::min(t / 0.3f, 1.0f) : 1.0f + 2.0f * t) / kRate;
            x[static_cast<size_t>(at + i)] += (big ? 1.2f : 0.9f) * std::exp(-t / tau) * std::sin(phase) * std::min(t / 0.004f, 1.0f);
        }
    }
    if (big) {
        const float k = 1.0f - std::exp(-kTwoPi * 600.0f / kRate);
        float       lo = 0.0f, lo2 = 0.0f;
        for (int i = 0; i < n; ++i) {
            const float t = static_cast<float>(i) / kRate;
            lo += ((dice.Next() * 2.0f - 1.0f) - lo) * k;
            lo2 += (lo - lo2) * k;
            x[static_cast<size_t>(i)] += 3.0f * lo2 * std::exp(-t / 0.35f) * std::min(t / 0.03f, 1.0f);
        }
    }
    const int   drops  = big ? 900 : 160;
    const float spread = big ? 1.6f : 0.5f;  // s: thrown up and back down (most about half way)
    for (int k = 0; k < drops; ++k) {
        const float when = (big ? 0.08f : 0.03f) + spread * 0.5f * (dice.Next() + dice.Next());
        const int   at   = static_cast<int>(when * kRate);
        if (at >= n) continue;
        const float amp = (0.03f + 0.09f * dice.Next()) * (big ? 0.8f : 1.0f);
        AddTick(x, at, amp, 0.0008f, 7000.0f, dice);
        if (dice.Next() < 0.5f) AddBubble(x, at + 40, 1100.0f + 3400.0f * dice.Next(), amp * 1.3f, 6.0f + 10.0f * dice.Next());
    }
    return Store(x, 0.9f);
}

// A round going into the water: a crack of a slap, a bright bubble shooting up in pitch, and a few
// drops.
se::PcmData MakePlip(Dice& dice) {
    const int          n = static_cast<int>(kRate * 0.35f);
    std::vector<float> x(static_cast<size_t>(n), 0.0f);
    AddTick(x, 0, 1.0f, 0.0012f, 9000.0f, dice);
    AddBubble(x, 60, 1300.0f + 700.0f * dice.Next(), 1.1f, 9.0f);
    for (int k = 0; k < 10; ++k) {
        const int at = static_cast<int>((0.04f + 0.22f * dice.Next()) * kRate);
        AddTick(x, at, 0.06f, 0.0006f, 8000.0f, dice);
        if (dice.Next() < 0.6f) AddBubble(x, at + 30, 1800.0f + 3000.0f * dice.Next(), 0.12f, 12.0f);
    }
    return Store(x, 0.85f);
}

// Legs pushed through water: a swish that swells and falls, and the water running off in drops.
se::PcmData MakeWade(Dice& dice) {
    const int          n = static_cast<int>(kRate * 0.7f);
    std::vector<float> x(static_cast<size_t>(n), 0.0f);
    const float        kLo = 1.0f - std::exp(-kTwoPi * 2200.0f / kRate), kHi = 1.0f - std::exp(-kTwoPi * 280.0f / kRate);
    float              lo = 0.0f, hi = 0.0f;
    const float        peak = 0.12f + 0.06f * dice.Next();
    for (int i = 0; i < n; ++i) {
        const float t = static_cast<float>(i) / kRate;
        lo += ((dice.Next() * 2.0f - 1.0f) - lo) * kLo;
        hi += (lo - hi) * kHi;  // (what is left of it between 280 and 2200 Hz)
        const float swell = t < peak ? t / peak : std::exp(-(t - peak) / 0.13f);
        x[static_cast<size_t>(i)] += 1.4f * (lo - hi) * swell * swell;
    }
    for (int k = 0; k < 26; ++k) {
        const int   at  = static_cast<int>((0.08f + 0.5f * dice.Next()) * kRate);
        const float amp = 0.04f + 0.08f * dice.Next();
        AddTick(x, at, amp, 0.0007f, 6000.0f, dice);
        if (dice.Next() < 0.5f) AddBubble(x, at + 30, 900.0f + 2600.0f * dice.Next(), amp, 8.0f);
    }
    return Store(x, 0.8f);
}

// A breath let out under water: a dozen bubbles, big ones (low notes), in a short burst.
se::PcmData MakeBubbles(Dice& dice) {
    const int          n = static_cast<int>(kRate * 0.9f);
    std::vector<float> x(static_cast<size_t>(n), 0.0f);
    for (int k = 0; k < 14; ++k) {
        const int at = static_cast<int>(0.55f * dice.Next() * dice.Next() * kRate);
        AddBubble(x, at, 260.0f + 600.0f * dice.Next(), 0.4f + 0.6f * dice.Next(), 0.5f + 1.5f * dice.Next());
    }
    return Store(x, 0.8f);
}

// Two seconds of what one hears with one's head under: a low rumble that swells and settles (the
// sea moving, far sounds carried a long way), joined on to itself (its last half second faded into
// its first).
se::PcmData MakeDeep(Dice& dice) {
    const int          n = kRate * 2, fade = kRate / 2;
    std::vector<float> y(static_cast<size_t>(n + fade), 0.0f);
    const float        k = 1.0f - std::exp(-kTwoPi * 220.0f / kRate);
    float              a = 0.0f, b = 0.0f;
    for (size_t i = 0; i < y.size(); ++i) {
        a += ((dice.Next() * 2.0f - 1.0f) - a) * k;
        b += (a - b) * k;
        y[i] = b;
    }
    std::vector<float> x(static_cast<size_t>(n), 0.0f);
    for (int i = 0; i < n; ++i) {
        // (a swell that comes round once in the two seconds)
        const float swell = 0.75f + 0.25f * std::sin(kTwoPi * static_cast<float>(i) / static_cast<float>(n));
        float       v     = y[static_cast<size_t>(i)];
        if (i < fade) {
            const float w = static_cast<float>(i) / static_cast<float>(fade);
            v             = v * w + y[static_cast<size_t>(n + i)] * (1.0f - w);
        }
        x[static_cast<size_t>(i)] = v * swell;
    }
    return Store(x, 0.7f);
}

}  // namespace

glm::vec3 AirBands(float metres) {
    const se::acoustics::Bands g = se::acoustics::AirGains(metres);
    return {g[se::acoustics::kLow], g[se::acoustics::kMid], g[se::acoustics::kHigh]};
}

float AirLowpass(float cutoff) {
    if (cutoff <= 0.0f) return 1.0f;
    // OpenAL's low-pass is a shelf at 5 kHz: everything above it is turned down by one gain. Give
    // it what a one-pole filter at `cutoff` leaves at 5 kHz.
    const float r = 5000.0f / cutoff;
    return std::clamp(1.0f / std::sqrt(1.0f + r * r), 0.05f, 1.0f);
}

void HighPass(std::vector<int16_t>& samples, int rate, float hz) {
    if (hz <= 0.0f || rate <= 0 || samples.empty() || hz >= 0.45f * static_cast<float>(rate)) return;
    std::vector<float> x(samples.begin(), samples.end());
    // Butterworth, 4th order: two biquads (the RBJ cookbook's high-pass) with the Q of its two pole pairs.
    for (const float q : {0.5412f, 1.3066f}) {
        const float w = kTwoPi * hz / static_cast<float>(rate), cw = std::cos(w), al = std::sin(w) / (2.0f * q), a0 = 1.0f + al;
        const float b0 = 0.5f * (1.0f + cw) / a0, b1 = -(1.0f + cw) / a0, a1 = -2.0f * cw / a0, a2 = (1.0f - al) / a0;
        float x1 = 0.0f, x2 = 0.0f, y1 = 0.0f, y2 = 0.0f;
        for (float& v : x) {
            const float y = b0 * v + b1 * x1 + b0 * x2 - a1 * y1 - a2 * y2;
            x2 = x1, x1 = v, y2 = y1, y1 = y, v = y;
        }
    }
    for (size_t i = 0; i < samples.size(); ++i) samples[i] = static_cast<int16_t>(std::lround(std::clamp(x[i], -32768.0f, 32767.0f)));
}

// Of a recording (mono): the part LookAtStep says is the step, its cut ends faded.
static se::PcmData CutStep(const se::PcmData& mono, const StepLook& look) {
    se::PcmData cut;
    cut.channels = 1, cut.sampleRate = mono.sampleRate;
    const size_t end = std::min(look.end, mono.samples.size());
    if (look.start >= end) return cut;
    cut.samples.assign(mono.samples.begin() + static_cast<long>(look.start), mono.samples.begin() + static_cast<long>(end));
    // (a fade in where its start was cut, 3 ms; out over its last third, 15 to 90 ms, squared so
    // the cut tail goes quiet early)
    const size_t in  = look.start > 0 ? static_cast<size_t>(mono.sampleRate / 333) : 0;
    const size_t out = std::clamp(cut.samples.size() / 3, static_cast<size_t>(mono.sampleRate / 66), static_cast<size_t>(mono.sampleRate * 9 / 100));
    for (size_t j = 0; j < cut.samples.size(); ++j) {
        float v = 1.0f;
        if (j < in) v = static_cast<float>(j) / static_cast<float>(in);
        if (j + out > cut.samples.size()) {
            const float f = static_cast<float>(cut.samples.size() - j) / static_cast<float>(out);
            v             = std::min(v, f * f);
        }
        cut.samples[j] = static_cast<int16_t>(std::lround(cut.samples[j] * v));
    }
    return cut;
}

StepLook LookAtStep(const int16_t* mono, size_t frames, int rate) {
    StepLook l;
    const size_t w = static_cast<size_t>(std::max(rate / 200, 1));  // 5 ms
    const size_t n = frames / w;
    if (n < 4 || rate <= 0) return l;
    std::vector<float> env(n);
    float              top = 1e-9f;
    size_t             peak = 0;
    for (size_t k = 0; k < n; ++k) {
        double s = 0.0;
        for (size_t i = k * w; i < (k + 1) * w; ++i) s += double(mono[i]) * mono[i];
        env[k] = static_cast<float>(std::sqrt(s / double(w))) / 32768.0f;
        if (env[k] > top) top = env[k], peak = k;
    }
    auto db = [&](size_t k) { return 20.0f * std::log10(std::max(env[k], 1e-9f) / top); };
    size_t first = peak, last = peak;
    for (size_t k = 0; k < n; ++k)
        if (db(k) > -20.0f) last = k, first = std::min(first, k);
    l.active = static_cast<float>((last - first + 1) * w) / static_cast<float>(rate);
    l.start  = first * w > static_cast<size_t>(rate / 100) ? first * w - static_cast<size_t>(rate / 100) : 0;  // (10 ms before)
    // Its end: 24 dB under the peak, and never more than 0.22 s past it (mud, sand and leaves ring
    // on for half a second: heard under the next step, a hiss after each one).
    size_t dead = n;
    for (size_t k = peak; k < n; ++k)
        if (db(k) < -24.0f) {
            dead = k;
            break;
        }
    l.end = std::min({dead * w, frames, peak * w + static_cast<size_t>(0.22f * static_cast<float>(rate)), l.start + static_cast<size_t>(0.35f * static_cast<float>(rate))});
    // The part within 20 dB of the peak: its level and its spectrum (a Hann window, zero-padded).
    const size_t a = first * w, b = std::min((last + 1) * w, frames);
    double       s = 0.0;
    for (size_t i = a; i < b; ++i) s += double(mono[i]) * mono[i];
    l.level = 10.0f * std::log10(static_cast<float>(s / double(std::max<size_t>(b - a, 1))) / (32768.0f * 32768.0f) + 1e-12f);
    size_t N = 1;
    while (N < b - a && N < 16384) N <<= 1;
    std::vector<std::complex<float>> f(N);
    const size_t m = std::min(b - a, N);
    for (size_t i = 0; i < m; ++i) f[i] = mono[a + i] / 32768.0f * (0.5f - 0.5f * std::cos(6.2831853f * static_cast<float>(i) / static_cast<float>(std::max<size_t>(m - 1, 1))));
    for (size_t i = 1, j = 0; i < N; ++i) {  // (an iterative radix-2 FFT)
        size_t bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(f[i], f[j]);
    }
    for (size_t len = 2; len <= N; len <<= 1) {
        const std::complex<float> step = std::polar(1.0f, -6.2831853f / static_cast<float>(len));
        for (size_t i = 0; i < N; i += len) {
            std::complex<float> t(1.0f, 0.0f);
            for (size_t k = 0; k < len / 2; ++k, t *= step) {
                const std::complex<float> u = f[i + k], v = f[i + k + len / 2] * t;
                f[i + k] = u + v, f[i + k + len / 2] = u - v;
            }
        }
    }
    const float nyq = 0.95f * static_cast<float>(rate) / 2.0f, hiCut = std::min(8000.0f, nyq);
    double      all = 0.0, under = 0.0, over = 0.0, moment = 0.0, band = 0.0, logs = 0.0;
    int         bins = 0;
    for (size_t k = 1; k < N / 2; ++k) {
        const float  hz = static_cast<float>(k) * static_cast<float>(rate) / static_cast<float>(N);
        const double p  = double(std::norm(f[k])) + 1e-20;
        if (hz < 20.0f) continue;
        all += p, under += hz < 400.0f ? p : 0.0, over += hz > 2000.0f ? p : 0.0;
        if (hz >= 100.0f && hz <= hiCut) moment += hz * p, band += p, logs += std::log(p), ++bins;
    }
    l.low      = static_cast<float>(under / std::max(all, 1e-20));
    l.high     = static_cast<float>(over / std::max(all, 1e-20));
    l.centroid = band > 0.0 ? static_cast<float>(moment / band) : 0.0f;
    l.flatness = bins ? static_cast<float>(std::exp(logs / bins) / (band / bins)) : 0.0f;
    return l;
}

std::vector<bool> OddOnesOut(const std::vector<StepLook>& set) {
    const size_t      n = set.size();
    std::vector<bool> odd(n, false);
    if (n < 4) return odd;
    // Timbre (where its energy is, how noisy, how much is low) and how long it lasts; each against
    // the set's median, in spreads of the set (with a floor: a tight set is not a strict one).
    auto feature = [](const StepLook& l, int k) {
        return k == 0 ? std::log(std::max(l.centroid, 1.0f)) : k == 1 ? l.flatness : k == 2 ? l.low : std::log(std::max(l.active, 0.005f));
    };
    const float       floor[4] = {0.15f, 0.04f, 0.03f, 0.15f};
    std::vector<float> worst(n, 0.0f);
    for (int k = 0; k < 4; ++k) {
        std::vector<float> v(n);
        for (size_t i = 0; i < n; ++i) v[i] = feature(set[i], k);
        std::vector<float> s = v;
        std::nth_element(s.begin(), s.begin() + static_cast<long>(n / 2), s.end());
        const float med = s[n / 2];
        for (float& x : s) x = std::abs(x - med);
        std::nth_element(s.begin(), s.begin() + static_cast<long>(n / 2), s.end());
        const float spread = std::max(1.4826f * s[n / 2], floor[k]);
        for (size_t i = 0; i < n; ++i) worst[i] = std::max(worst[i], std::abs(v[i] - med) / spread);
    }
    size_t out = 0;
    for (size_t i = 0; i < n; ++i) out += (odd[i] = worst[i] > 3.5f) ? 1 : 0;
    if (out > n / 2) {  // (not a set at all: keep the half most like the middle)
        std::vector<size_t> order(n);
        for (size_t i = 0; i < n; ++i) order[i] = i;
        std::sort(order.begin(), order.end(), [&](size_t x, size_t y) { return worst[x] < worst[y]; });
        for (size_t i = 0; i < n; ++i) odd[order[i]] = i >= (n + 1) / 2;
    }
    return odd;
}

// A foot sound's level, each time: up to this many dB either way of its own.
constexpr float kFootLevelDb = 2.0f;

struct Audio::Impl {
    bool                                owns = false;  // made the AudioSystem (tests bring their own)
    std::vector<const se::AudioClip*>   bank[static_cast<int>(Cue::Count)];
    int                                 last[static_cast<int>(Cue::Count)];
    // The surface pack (Sound.h Ground): for each ground but concrete, its steps [0] and its
    // scrapes [1]; a foot cue on that ground plays one of these in place of its own.
    std::vector<const se::AudioClip*>   groundSet[kGrounds][2];
    std::vector<float>                  groundGain[kGrounds][2];  // each one's level, to bring it to its set's middle
    std::vector<std::string>            groundName[kGrounds][2];  // each one's file
    int                                 groundLast[kGrounds][2];
    std::string                         lastRecording;   // the file the last foot sound on the surface pack played
    float                               lastLevelDb = 0.0f;  // the level the last foot sound was given on top of its own, dB
    std::vector<std::string>            names;  // clips made here, unloaded at Shutdown
    // The engines (world/EngineSynth.h): each kind's loops, lowest revs first.
    const se::AudioClip* engine[static_cast<int>(EngineKind::Count)][kEngineLoops] = {};
    const se::AudioClip *skid = nullptr, *roll = nullptr;
    const se::AudioClip* deep   = nullptr;  // the sound of being under water (a loop)
    se::SoundId          deepId = 0;
    float                under  = 0.0f;  // m the listener is under water (0: in the air)
    struct Car {
        // Two voices for the engine: one plays the even loops, the other the odd ones, so the two
        // loops either side of the revs are always one on each, and a voice changes loop only
        // while it is silent.
        se::SoundId voice[2] = {0, 0};
        int         loop[2]  = {-1, -1};
        se::SoundId skid = 0, roll = 0;
        int         car = -1, kind = -1;
        float       load = 0.0f;  // the pedal, eased: an engine does not change its note in a frame
    } cars[kEngines];
    glm::vec3 ear{0.0f};
    float     volume     = 0.8f;
    bool      muted      = false;
    int       recordings = 0;
    Dice      dice;
    // InitRecording: the file, the HRTF asked for, the mix so far, the part of a sample owed.
    std::string          recordTo;
    int                  recordHrtf = -1;
    std::vector<int16_t> recorded;
    double               recordOwed = 0.0;
    std::vector<float>   recordBlock;

    static se::AudioSystem* Sys() { return se::AudioSystem::GetAudioSystem(); }
    static bool InWater(Cue c) { return c == Cue::SplashBig || c == Cue::SplashSmall || c == Cue::BulletPlip || c == Cue::Wade || c == Cue::Bubbles; }

    const se::AudioClip* Made(const std::string& name, const se::PcmData& pcm) {
        const se::AudioClip* clip = se::AudioManager::FromPcm(name, pcm);
        if (clip) names.push_back(name);
        return clip;
    }

    void Start(const Sound& s) {
        const int cue    = static_cast<int>(s.cue);
        auto*     set    = &bank[cue];
        int*      lastOf = &last[cue];
        float     ground = 1.0f;
        const std::vector<float>*       levels = nullptr;
        const std::vector<std::string>* files  = nullptr;
        // A foot on something other than concrete: that ground's steps (a scuff or a turn: its scrapes).
        if (s.ground != Ground::Concrete && IsFootCue(s.cue)) {
            const int g = static_cast<int>(s.ground), k = (s.cue == Cue::Scuff || s.cue == Cue::Pivot) ? 1 : 0;
            if (!groundSet[g][k].empty()) set = &groundSet[g][k], lastOf = &groundLast[g][k], ground = Info(s.ground).gain, levels = &groundGain[g][k], files = &groundName[g][k];
        }
        if (set->empty()) return;
        const CueInfo& info = Info(s.cue);
        const float    dist = glm::distance(s.pos, ear);
        const Heard    h    = Hear(dist, info.ref);
        const float    gain = std::min(info.gain * ground * s.gain * h.gain * OccludedGain(s.occluded), 1.5f);
        if (gain < 0.003f) return;
        // One of its recordings, not the one it played last.
        const int n     = static_cast<int>(set->size());
        int       which = static_cast<int>(dice.Next() * static_cast<float>(n)) % n;
        if (n > 1 && which == *lastOf) which = (which + 1) % n;
        *lastOf = which;
        // A foot: a little louder or quieter each time, as no two steps of a person are alike.
        const float levelDb = IsFootCue(s.cue) ? kFootLevelDb * (dice.Next() * 2.0f - 1.0f) : 0.0f;
        const float vary    = std::pow(10.0f, levelDb / 20.0f);
        if (IsFootCue(s.cue)) lastLevelDb = levelDb, lastRecording = files ? (*files)[static_cast<size_t>(which)] : std::string();
        se::SoundDesc d;
        d.clip      = (*set)[static_cast<size_t>(which)];
        d.position  = s.pos;
        d.volume    = std::min((levels ? gain * (*levels)[static_cast<size_t>(which)] : gain) * vary, 1.5f);
        d.pitch     = std::clamp(s.pitch * (1.0f + info.jitter * (dice.Next() * 2.0f - 1.0f)), 0.25f, 4.0f);
        // The air takes the top over the way, by band (ISO 9613-1: a kilometre leaves the high
        // 40 dB down, the low nearly all); a wall between takes more of it.
        d.bands     = AirBands(dist);
        d.sendBands = d.bands;
        d.lowpass   = AirLowpass(OccludedCutoff(s.occluded));
        d.delay     = s.delay + h.delay;  // its own delay, and the way from there to the ear
        d.attenuate = false;              // Hear() has said how loud it arrives
        // A sound in the listener's space rings in it; one beyond a wall, less.
        d.reverbSend = 1.0f - 0.7f * Saturate(s.occluded);
        // The ear under water: what is in the air comes through the surface faint and dull; what
        // is in the water itself (its splashes and bubbles) is heard well.
        if (under > 0.0f && !InWater(s.cue)) {
            d.volume *= 0.3f;
            d.lowpass = std::min(d.lowpass, AirLowpass(500.0f));
        }
        Sys()->Play(d);
    }

    void StopCar(Car& car) {
        for (se::SoundId* id : {&car.voice[0], &car.voice[1], &car.skid, &car.roll}) Sys()->Stop(*id), *id = 0;
        car.loop[0] = car.loop[1] = -1;
        car.car = car.kind = -1;
    }

    se::SoundId Loop(const se::AudioClip* clip, const glm::vec3& pos) {
        se::SoundDesc d;
        d.clip      = clip;
        d.position  = pos;
        d.volume    = 0.0f;
        d.loop      = true;
        d.attenuate = false;
        d.priority  = kLoopPriority;
        return Sys()->Play(d);
    }
};

Audio::Audio() : impl_(std::make_unique<Impl>()) {}
Audio::~Audio() { Shutdown(); }

constexpr int kRecordRate = 48000;

bool Audio::InitRecording(const std::string& soundsDir, const std::string& wavPath, int hrtf) {
    Shutdown();
    if (se::AudioSystem::GetAudioSystem()) {
        std::printf("## audio: an AudioSystem is already running: not recorded\n");
        return Open(soundsDir);
    }
    impl_->recordTo = wavPath, impl_->recordHrtf = hrtf;
    return Open(soundsDir);
}

bool Audio::Init(const std::string& soundsDir) {
    Shutdown();
    return Open(soundsDir);
}

bool Audio::Open(const std::string& soundsDir) {
    Impl& a = *impl_;
    if (!se::AudioSystem::GetAudioSystem()) {
        se::AudioOptions o;
        o.voices = kVoices + kEngines * 4;
        if (!a.recordTo.empty()) {
            o.loopback = true, o.loopbackRate = kRecordRate;
            o.hrtf = a.recordHrtf == 1 ? se::HrtfMode::On : a.recordHrtf == 0 ? se::HrtfMode::Off : se::HrtfMode::Auto;
        }
        if (!se::AudioSystem::Initialise(o)) {
            a.recordTo.clear();
            std::printf("## audio: no sound device (or no OpenAL32.dll): silent\n");
            return false;
        }
        a.owns = true;
    }
    // The recordings.
    std::error_code ec;
    for (int c = 0; c < static_cast<int>(Cue::Count); ++c) {
        a.last[c]          = -1;
        const char* folder = Info(static_cast<Cue>(c)).folder;
        if (!folder || !*folder) continue;
        std::vector<std::filesystem::path> files;
        for (const auto& e : std::filesystem::directory_iterator(std::filesystem::path(soundsDir) / folder, ec)) {
            if (e.path().extension() == ".wav" || e.path().extension() == ".WAV") files.push_back(e.path());
        }
        std::sort(files.begin(), files.end());
        for (const auto& f : files) {
            const std::string name = f.generic_string();
            // Steps, scrapes and cloth: the rumble under them taken out (kStepFloorHz), and cut where
            // the step is over (LookAtStep), as the surface pack below. A landing: the rumble only.
            const Cue   cue   = static_cast<Cue>(c);
            const bool  land  = cue == Cue::Jump || cue == Cue::Land;
            const float floor = cue == Cue::Cloth ? kClothFloorHz : land ? kLandFloorHz : IsFootCue(cue) ? kStepFloorHz : 0.0f;
            if (floor > 0.0f) {
                se::PcmData pcm;
                if (!se::DecodeWavFile(name, pcm)) continue;
                se::MixToMono(pcm);
                ++a.recordings;
                HighPass(pcm.samples, pcm.sampleRate, floor);
                if (!land) {
                    const StepLook look = LookAtStep(pcm.samples.data(), pcm.Frames(), pcm.sampleRate);
                    if (look.end <= look.start) continue;
                    pcm = CutStep(pcm, look);
                }
                if (const se::AudioClip* clip = a.Made(name, pcm)) a.bank[c].push_back(clip);
                continue;
            }
            if (const se::AudioClip* clip = se::AudioManager::Load(name, true)) {
                a.bank[c].push_back(clip), a.names.push_back(name), ++a.recordings;
            }
        }
    }
    // The surface pack: each ground's "folder/name" lists, the files named name_NN.wav there. The
    // pack is uneven; each set is made alike as it is read: clipped bits of a step (under 0.08 s)
    // and long runs of them (over 2 s) left out; each played from just before its peak to where it
    // has died away (LookAtStep); the ones unlike the rest of their set left out (OddOnesOut: a
    // puddle's plop among mud steps); the others brought to the set's middle level. Steps the user
    // picked (GroundInfo::picked): all of them, down to crunches of 20 ms.
    int         perGround[kGrounds] = {};
    std::string unlike;
    for (int g = 0; g < kGrounds; ++g) {
        for (int k = 0; k < 2; ++k) {
            a.groundLast[g][k] = -1;
            const GroundInfo& gi     = Info(static_cast<Ground>(g));
            const std::string list   = k == 0 ? gi.steps : gi.scuffs;
            const bool        picked = k == 0 && gi.picked;
            const float       least  = picked ? 0.02f : 0.08f;  // s
            struct Read {
                std::string name;
                se::PcmData pcm;
                StepLook    look;
            };
            std::vector<Read> reads;
            size_t            from = 0;
            while (from < list.size()) {
                size_t end = list.find(';', from);
                if (end == std::string::npos) end = list.size();
                const std::string entry = list.substr(from, end - from);
                from                    = end + 1;
                const size_t slash      = entry.rfind('/');
                if (slash == std::string::npos) continue;
                const std::string prefix = entry.substr(slash + 1);
                std::vector<std::filesystem::path> files;
                for (const auto& e : std::filesystem::directory_iterator(std::filesystem::path(soundsDir) / entry.substr(0, slash), ec)) {
                    if (e.path().extension() != ".wav" && e.path().extension() != ".WAV") continue;
                    std::string stem = e.path().stem().string();
                    const size_t us  = stem.find_last_of('_');
                    if (us != std::string::npos && us + 1 < stem.size() && stem.find_first_not_of("0123456789", us + 1) == std::string::npos) stem.resize(us);
                    if (stem == prefix) files.push_back(e.path());
                }
                std::sort(files.begin(), files.end());
                for (const auto& f : files) {
                    Read r;
                    r.name = f.generic_string();
                    if (!se::DecodeWavFile(r.name, r.pcm)) continue;
                    se::MixToMono(r.pcm);
                    ++a.recordings;
                    if (r.pcm.Seconds() < least || r.pcm.Seconds() > 2.0f) continue;
                    HighPass(r.pcm.samples, r.pcm.sampleRate, kStepFloorHz);
                    r.look = LookAtStep(r.pcm.samples.data(), r.pcm.Frames(), r.pcm.sampleRate);
                    if (r.look.end < r.look.start + static_cast<size_t>(least / 2.0f * static_cast<float>(r.pcm.sampleRate))) continue;  // (under 40 ms left; 10 ms picked)
                    reads.push_back(std::move(r));
                }
            }
            std::vector<StepLook> looks;
            for (const Read& r : reads) looks.push_back(r.look);
            const std::vector<bool> odd = picked ? std::vector<bool>(looks.size(), false) : OddOnesOut(looks);
            std::vector<float>      levels;
            for (size_t i = 0; i < reads.size(); ++i)
                if (!odd[i]) levels.push_back(reads[i].look.level);
            if (levels.empty()) continue;
            std::nth_element(levels.begin(), levels.begin() + static_cast<long>(levels.size() / 2), levels.end());
            const float middle = levels[levels.size() / 2];
            for (size_t i = 0; i < reads.size(); ++i) {
                const Read& r = reads[i];
                if (odd[i]) {
                    const std::filesystem::path p(r.name);
                    unlike += (unlike.empty() ? "" : ", ") + p.parent_path().filename().string() + "/" + p.stem().string();
                    continue;
                }
                if (const se::AudioClip* clip = a.Made(r.name, CutStep(r.pcm, r.look))) {
                    a.groundSet[g][k].push_back(clip), a.groundName[g][k].push_back(r.name), ++perGround[g];
                    a.groundGain[g][k].push_back(std::clamp(std::pow(10.0f, (middle - r.look.level) / 20.0f), 0.3f, 3.0f));
                }
            }
        }
    }
    std::string grounds;
    for (int g = 1; g < kGrounds; ++g) grounds += std::string(g > 1 ? ", " : "") + Info(static_cast<Ground>(g)).name + " " + std::to_string(perGround[g]);
    std::printf("## audio: footsteps by ground: %s\n", grounds.c_str());
    if (!unlike.empty()) std::printf("## audio: unlike the rest of their set, left out: %s\n", unlike.c_str());
    // What is made here.
    for (int k = 0; k < 3; ++k) {
        if (const auto* crash = a.Made("loco/crash" + std::to_string(k), MakeCrash(a.dice))) a.bank[static_cast<int>(Cue::CarCrash)].push_back(crash);
    }
    for (int kind = 0; kind < static_cast<int>(EngineKind::Count); ++kind) {
        for (int k = 0; k < kEngineLoops; ++k) {
            const std::vector<float> loop = MakeEngineLoop(static_cast<EngineKind>(kind), kEngineRpm[k], static_cast<uint32_t>(kind * 16 + k + 1));
            a.engine[kind][k] = a.Made("loco/engine_" + std::to_string(kind) + "_" + std::to_string(k), Store(loop, 0.9f));
        }
    }
    a.skid = a.Made("loco/skid", MakeSkid(a.dice));
    a.roll = a.Made("loco/roll", Store(MakeRollLoop(7u), 0.8f));
    // The water's.
    const struct {
        Cue         cue;
        const char* name;
        int         count;
    } kWater[] = {{Cue::SplashBig, "splash_big", 3}, {Cue::SplashSmall, "splash_small", 4}, {Cue::BulletPlip, "plip", 4}, {Cue::Wade, "wade", 5}, {Cue::Bubbles, "bubbles", 3}};
    for (const auto& w : kWater) {
        for (int k = 0; k < w.count; ++k) {
            const std::string name = std::string("loco/") + w.name + std::to_string(k);
            const se::PcmData pcm  = w.cue == Cue::SplashBig     ? MakeSplash(true, a.dice)
                                     : w.cue == Cue::SplashSmall ? MakeSplash(false, a.dice)
                                     : w.cue == Cue::BulletPlip  ? MakePlip(a.dice)
                                     : w.cue == Cue::Wade        ? MakeWade(a.dice)
                                                                 : MakeBubbles(a.dice);
            if (const auto* clip = a.Made(name, pcm)) a.bank[static_cast<int>(w.cue)].push_back(clip);
        }
    }
    a.deep = a.Made("loco/deep", MakeDeep(a.dice));
    SetVolume(a.volume);
    auto* sys = Impl::Sys();
    std::printf("## audio: %d recordings from %s; '%s' %d Hz, %d voices, HRTF %s\n", a.recordings, soundsDir.c_str(), sys->DeviceName().c_str(), sys->SampleRate(), sys->Stats().voices,
                sys->HrtfActive() ? "on" : "off");
    if (a.recordings == 0) std::printf("## audio: no recordings there (scripts\\sounds.ps1 puts them): engines and knocks only\n");
    if (!a.recordTo.empty()) std::printf("## audio: mixing into memory, to %s at the end (nothing heard)\n", a.recordTo.c_str());
    return true;
}

void Audio::Shutdown() {
    Impl& a = *impl_;
    if (!a.recordTo.empty() && !a.recorded.empty()) {
        std::vector<uint8_t> w;
        auto put = [&](uint32_t v, int n) { for (int k = 0; k < n; ++k) w.push_back(static_cast<uint8_t>(v >> (8 * k))); };
        const uint32_t bytes = static_cast<uint32_t>(a.recorded.size() * 2);
        w.insert(w.end(), {'R', 'I', 'F', 'F'}), put(36 + bytes, 4), w.insert(w.end(), {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '});
        put(16, 4), put(1, 2), put(2, 2), put(kRecordRate, 4), put(kRecordRate * 4, 4), put(4, 2), put(16, 2);
        w.insert(w.end(), {'d', 'a', 't', 'a'}), put(bytes, 4);
        if (FILE* f = std::fopen(a.recordTo.c_str(), "wb")) {
            std::fwrite(w.data(), 1, w.size(), f), std::fwrite(a.recorded.data(), 2, a.recorded.size(), f), std::fclose(f);
            std::printf("## audio: %.1f s mixed, written to %s\n", static_cast<double>(a.recorded.size() / 2) / kRecordRate, a.recordTo.c_str());
        } else {
            std::printf("## audio: cannot write %s\n", a.recordTo.c_str());
        }
    }
    a.recordTo.clear(), a.recorded.clear(), a.recordOwed = 0.0, a.recordHrtf = -1;
    if (Impl::Sys()) {
        for (auto& car : a.cars) a.StopCar(car);
        if (a.deepId) Impl::Sys()->Stop(a.deepId);
        for (const auto& name : a.names) se::AudioManager::Unload(name);  // (stops what still plays them)
        if (a.owns) se::AudioSystem::Destroy();
    }
    a.names.clear();
    for (auto& set : a.bank) set.clear();
    for (auto& kind : a.engine) for (auto& clip : kind) clip = nullptr;
    a.skid = a.roll = nullptr;
    a.deep = nullptr, a.deepId = 0, a.under = 0.0f;
    a.recordings                        = 0;
    a.owns                              = false;
}

bool Audio::Ready() const { return Impl::Sys() != nullptr && impl_->engine[0][0] != nullptr; }

void Audio::SetListener(const glm::vec3& pos, const glm::vec3& forward) {
    impl_->ear = pos;
    if (Ready()) Impl::Sys()->SetListener(pos, SafeNormalize(forward, glm::vec3(0.0f, 0.0f, -1.0f)), kUp);
}

void Audio::Play(const std::vector<Sound>& sounds) {
    if (!Ready()) return;
    for (const Sound& s : sounds) impl_->Start(s);
}

void Audio::Update(float dt) {
    if (!Ready()) return;
    Impl& a = *impl_;
    Impl::Sys()->Update(dt);
    if (a.recordTo.empty() || dt <= 0.0f) return;
    // The frame's worth of sound, as a sound card would have played it meanwhile.
    a.recordOwed += static_cast<double>(dt) * kRecordRate;
    const int frames = static_cast<int>(a.recordOwed);
    a.recordOwed -= frames;
    if (frames <= 0) return;
    a.recordBlock.resize(static_cast<size_t>(frames) * 2);
    if (!Impl::Sys()->Render(a.recordBlock.data(), frames)) return;
    for (float v : a.recordBlock) a.recorded.push_back(static_cast<int16_t>(std::lround(std::clamp(v, -1.0f, 1.0f) * 32767.0f)));
}

void Audio::Engines(const std::vector<EngineSound>& engines) {
    if (!Ready()) return;
    Impl& a   = *impl_;
    auto* sys = Impl::Sys();
    // The nearest of those that make any noise (running, or sliding), three voices each.
    std::vector<const EngineSound*> heard;
    for (const EngineSound& e : engines) {
        if (e.on || e.skid > 0.02f) heard.push_back(&e);
    }
    std::sort(heard.begin(), heard.end(), [&](const EngineSound* x, const EngineSound* y) { return glm::distance(x->pos, a.ear) < glm::distance(y->pos, a.ear); });
    if (heard.size() > kEngines) heard.resize(kEngines);
    bool used[kEngines] = {};
    // Free first the slots of cars no longer heard, so a car coming in finds one.
    for (int k = 0; k < kEngines; ++k) {
        bool wanted = false;
        for (const EngineSound* e : heard) wanted = wanted || e->car == a.cars[k].car;
        if (!wanted && a.cars[k].car >= 0) a.StopCar(a.cars[k]);
    }
    for (const EngineSound* e : heard) {
        int slot = -1;
        for (int k = 0; k < kEngines && slot < 0; ++k) slot = a.cars[k].car == e->car ? k : -1;
        for (int k = 0; k < kEngines && slot < 0; ++k) slot = a.cars[k].car < 0 ? k : -1;
        if (slot < 0) continue;
        Impl::Car& car  = a.cars[slot];
        const int  kind = std::clamp(static_cast<int>(e->kind), 0, static_cast<int>(EngineKind::Count) - 1);
        if (car.car != e->car || car.kind != kind || !sys->IsPlaying(car.skid)) {
            a.StopCar(car);
            car.car  = e->car;
            car.kind = kind;
            car.skid = a.Loop(a.skid, e->pos);
            car.roll = a.Loop(a.roll, e->pos);
            car.load = e->throttle;
        }
        used[slot]             = true;
        const float       dist = glm::distance(e->pos, a.ear);
        const Heard       h    = Hear(dist, 9.0f);
        const EngineBlend mix  = BlendEngine(e->rpm);
        const int         want[2] = {mix.a % 2 == 0 ? mix.a : mix.b, mix.a % 2 == 0 ? mix.b : mix.a};
        for (int v = 0; v < 2; ++v) {
            if (car.loop[v] == want[v] && sys->IsPlaying(car.voice[v])) continue;
            sys->Stop(car.voice[v]);
            car.voice[v] = a.Loop(a.engine[kind][want[v]], e->pos);
            car.loop[v]  = want[v];
        }
        // The pedal: louder, and brighter. Off it the engine is turned by the car and only its low
        // part is heard.
        car.load += (Saturate(e->throttle) - car.load) * 0.18f;
        const float wet   = a.under > 0.0f ? 0.3f : 1.0f;  // (heard from under water: faint and dull)
        const float level = (e->on ? (0.22f + 0.60f * car.load) * h.gain * 0.55f : 0.0f) * wet;
        const float dull  = a.under > 0.0f ? AirLowpass(500.0f) : AirLowpass(900.0f + 5200.0f * car.load);
        const glm::vec3 air = AirBands(dist);
        for (int v = 0; v < 2; ++v) {
            const bool  lower = car.loop[v] == mix.a;
            const float part  = lower ? std::cos(mix.mix * kPi * 0.5f) : std::sin(mix.mix * kPi * 0.5f);
            sys->SetPosition(car.voice[v], e->pos);
            sys->SetPitch(car.voice[v], std::clamp(lower ? mix.pitchA : mix.pitchB, 0.4f, 2.5f));
            sys->SetVolume(car.voice[v], level * part);
            sys->SetLowpass(car.voice[v], dull), sys->SetBands(car.voice[v], air, air);
        }
        const float deep = a.under > 0.0f ? AirLowpass(500.0f) : 1.0f;
        sys->SetPosition(car.skid, e->pos), sys->SetPosition(car.roll, e->pos);
        sys->SetPitch(car.skid, std::clamp(0.8f + 0.02f * e->speed, 0.7f, 1.4f));
        sys->SetVolume(car.skid, Saturate(e->skid) * 0.5f * Hear(dist, 12.0f).gain);
        // Rolling: nothing standing still, all of it by 100 km/h; its note rises a little with the speed.
        const float rolling = Saturate(e->roll * e->speed / 28.0f);
        sys->SetPitch(car.roll, std::clamp(0.7f + 0.025f * e->speed, 0.7f, 1.6f));
        sys->SetVolume(car.roll, rolling * rolling * 0.45f * Hear(dist, 6.0f).gain * wet);
        for (se::SoundId id : {car.skid, car.roll}) sys->SetLowpass(id, deep), sys->SetBands(id, air, air);
    }
    for (int k = 0; k < kEngines; ++k) {
        if (!used[k] && a.cars[k].car >= 0) a.StopCar(a.cars[k]);
    }
}

void Audio::SetUnderwater(float depth) {
    if (!Ready()) return;
    Impl& a   = *impl_;
    auto* sys = Impl::Sys();
    a.under   = std::max(depth, 0.0f);
    if (a.under > 0.0f && a.deep) {
        if (!a.deepId || !sys->IsPlaying(a.deepId)) a.deepId = a.Loop(a.deep, a.ear);
        sys->SetPosition(a.deepId, a.ear);
        // (deeper, a little louder and duller)
        sys->SetVolume(a.deepId, std::min(0.25f + 0.02f * a.under, 0.45f));
        sys->SetLowpass(a.deepId, AirLowpass(std::max(1200.0f - 60.0f * a.under, 500.0f)));
    } else if (a.deepId) {
        sys->Stop(a.deepId);
        a.deepId = 0;
    }
}

bool Audio::Underwater() const { return impl_->under > 0.0f; }

se::ReverbDesc ReverbFor(const Acoustics& room) {
    se::ReverbDesc r;
    r.gain         = room.wet;
    r.decayTime    = room.decay;
    r.decayHFRatio = 0.7f;   // (furnishings, people and the air take the treble sooner)
    r.gainHF       = 0.85f;
    r.density      = 0.3f + 0.7f * Saturate(room.size / 8.0f);  // a small room: its echoes few and apart
    r.diffusion    = 0.9f;
    // Walls near: strong first reflections, soon.
    r.reflectionsGain  = std::clamp(1.2f - room.size / 12.0f, 0.1f, 1.0f) * room.closed;
    r.reflectionsDelay = room.early;
    r.lateGain         = 1.26f;
    r.lateDelay        = std::clamp(room.size / 343.0f, 0.004f, 0.1f);
    return r;
}

void Audio::SetRoom(const Acoustics& room) {
    if (Ready()) Impl::Sys()->SetReverb(ReverbFor(room));
}

void Audio::SetVolume(float volume) {
    impl_->volume = std::clamp(volume, 0.0f, 1.0f);
    if (Impl::Sys()) Impl::Sys()->SetMasterVolume(impl_->volume), Impl::Sys()->SetMuted(impl_->muted);
}
float Audio::Volume() const { return impl_->volume; }
void  Audio::SetMuted(bool muted) {
    impl_->muted = muted;
    if (Impl::Sys()) Impl::Sys()->SetMuted(muted);
}
bool Audio::Muted() const { return impl_->muted; }
int  Audio::Recordings() const { return impl_->recordings; }
int  Audio::Playing() const { return Impl::Sys() ? Impl::Sys()->Stats().playing : 0; }
int  Audio::GroundRecordings(Ground ground, bool scrapes) const { return static_cast<int>(impl_->groundSet[static_cast<int>(ground)][scrapes ? 1 : 0].size()); }
const std::string& Audio::LastFootRecording() const { return impl_->lastRecording; }
float Audio::LastFootLevelDb() const { return impl_->lastLevelDb; }

}  // namespace loco
