#include "app/SoundCloud.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "sim/Simulation.h"
#include "world/SoundField.h"

namespace loco {

namespace ac = se::acoustics;

namespace {

// 0..1 from a probe's index and a puff's, the same every frame.
float Hash01(uint32_t a, uint32_t b) {
    uint32_t h = a * 0x9E3779B1u ^ (b + 0x7F4A7C15u) * 0x85EBCA77u;
    h ^= h >> 15, h *= 0x2C1B3C6Du, h ^= h >> 12, h *= 0x297A2D39u, h ^= h >> 15;
    return static_cast<float>(h & 0xFFFFFFu) / 16777215.0f;
}

// Where puff k of a probe sits: in the probe's own cell, from knee to over the head.
glm::vec3 PuffAt(const glm::vec3& probe, uint32_t i, int k, float spacing) {
    const float dx = (Hash01(i, k * 3u + 0u) - 0.5f) * 0.9f * spacing, dz = (Hash01(i, k * 3u + 1u) - 0.5f) * 0.9f * spacing;
    const float dy = -1.2f + 2.5f * (static_cast<float>(k) + Hash01(i, k * 3u + 2u)) / static_cast<float>(SoundCloud::kPuffs);
    return probe + glm::vec3(dx, dy, dz);
}

float Db(float energy) { return 10.0f * std::log10(std::max(energy, 1e-12f)); }

}  // namespace

const char* SoundCloud::Name(Mode mode) {
    switch (mode) {
        case Mode::Off: return "Off";
        case Mode::Source: return "A sound from here";
        case Mode::Reverb: return "Reverberation level";
        case Mode::Decay: return "Decay time (T60)";
        case Mode::Closed: return "Closed in (no sky)";
        case Mode::Count: break;
    }
    return "?";
}

const char* SoundCloud::Unit(Mode mode) {
    switch (mode) {
        case Mode::Source:
        case Mode::Reverb: return "dB";
        case Mode::Decay: return "s";
        default: return "";
    }
}

void SoundCloud::Range(Mode mode, float& lo, float& hi) {
    switch (mode) {
        case Mode::Source: lo = -60.0f, hi = -6.0f; return;  // (-6 dB: 2 m off; -60 dB: 1000 m off in the open, or a wall between)
        case Mode::Reverb: lo = -30.0f, hi = 0.0f; return;
        case Mode::Decay: lo = 0.2f, hi = 2.5f; return;
        default: lo = 0.0f, hi = 1.0f; return;
    }
}

glm::vec3 SoundCloud::Heat(float t) {
    // Blue, cyan, green, yellow, red.
    static const glm::vec3 kStops[5] = {{0.15f, 0.3f, 1.0f}, {0.1f, 0.85f, 0.95f}, {0.25f, 0.9f, 0.25f}, {1.0f, 0.85f, 0.15f}, {1.0f, 0.2f, 0.1f}};
    const float            x = std::clamp(t, 0.0f, 1.0f) * 4.0f;
    const int              i = std::min(static_cast<int>(x), 3);
    return glm::mix(kStops[i], kStops[i + 1], x - static_cast<float>(i));
}

void SoundCloud::SetMode(Mode mode) {
    if (mode == settings.mode) return;
    settings.mode = mode;
    Range(mode, settings.lo, settings.hi);
}

void SoundCloud::Update(const SoundField& field, Simulation& sim, const glm::vec3& source, const glm::vec3& eye) {
    puffs_.clear();
    stats_.probes = stats_.puffs = 0;
    const Mode mode = settings.mode;
    if (mode == Mode::Off || !field.Ready()) return;
    const ac::Field&              F      = field.Field();
    const std::vector<ac::Probe>& probes = F.Probes();
    const int                     band   = std::clamp(settings.band, 0, 2);
    const bool                    fresh  = field.Key() != key_ || seen_.size() != probes.size();
    if (fresh) {
        key_ = field.Key();
        seen_.assign(probes.size(), 0);
        value_.assign(probes.size(), 0.0f);
        ray_      = SoundField::Rays(sim);
        spreadAt_ = glm::vec3(1e9f);
    }

    // The values.
    const glm::vec3 from = settings.pinned ? settings.pin : source;
    stats_.from          = from;
    if (mode == Mode::Source) {
        // (Worked out again when the sound has moved half a metre, or the band changed.)
        if (fresh || mode_ != mode || band_ != band || glm::distance(from, spreadAt_) > 0.5f) {
            const auto t0      = std::chrono::steady_clock::now();
            const auto arrived = F.Spread(from, ray_);
            stats_.spreadMs    = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
            stats_.reached     = 0;
            for (size_t i = 0; i < probes.size(); ++i) value_[i] = Db(arrived[i].energy[band]), stats_.reached += arrived[i].reached ? 1 : 0;
            spreadAt_ = from;
        }
    } else if (fresh || mode_ != mode || band_ != band) {
        for (size_t i = 0; i < probes.size(); ++i) {
            const ac::Probe& p = probes[i];
            value_[i]          = mode == Mode::Reverb ? Db(p.late[band]) : mode == Mode::Decay ? p.t60[band] : 1.0f - p.open;
        }
        spreadAt_ = glm::vec3(1e9f);
    }
    mode_ = mode, band_ = band;

    // The puffs round the eye, the nearest first.
    const float r2 = settings.radius * settings.radius, spacing = F.Settings().spacing;
    std::vector<std::pair<float, uint32_t>> close;
    for (uint32_t i = 0; i < probes.size(); ++i) {
        const glm::vec3 d = probes[i].pos - eye;
        const float     q = d.x * d.x + d.z * d.z;
        if (q < r2 && std::abs(d.y) < 30.0f) close.push_back({q, i});
    }
    std::sort(close.begin(), close.end());
    stats_.min = 1e9f, stats_.max = -1e9f;
    const float span  = std::max(settings.hi - settings.lo, 1e-6f);
    int         looks = 0;  // rays this frame (a puff is looked at once; the rest wait a frame)
    const int   most  = 9000;
    for (const auto& [q, i] : close) {
        const float v = value_[i];
        stats_.min = std::min(stats_.min, v), stats_.max = std::max(stats_.max, v);
        const float t = std::clamp((v - settings.lo) / span, 0.0f, 1.0f);
        if (t <= 0.0f) continue;
        ++stats_.probes;
        if (!(seen_[i] & 0x80)) {
            if (looks >= 3000) continue;
            uint8_t bits = 0x80;
            for (int k = 0; k < kPuffs; ++k) {
                const glm::vec3 at = PuffAt(probes[i].pos, i, k, spacing);
                const glm::vec3 d  = at - probes[i].pos;
                const float     L  = glm::length(d);
                ac::Hit         h;
                if (L < 1e-3f || !ray_(probes[i].pos, d / L, L + 0.3f, -1, h)) bits |= static_cast<uint8_t>(1u << k);
            }
            seen_[i] = bits, looks += kPuffs;
        }
        const int count = std::clamp(static_cast<int>(std::ceil(t * kPuffs)), 1, kPuffs);
        const glm::vec3 colour = Heat(t);
        for (int k = 0; k < count && static_cast<int>(puffs_.size()) < most; ++k) {
            if (!(seen_[i] & (1u << k))) continue;
            se::SceneRenderer::ParticleData p;
            p.Position = PuffAt(probes[i].pos, i, k, spacing);
            // (Thin where the value is low, the thickness mostly from how many puffs; none over
            // the eye, thinner near it: the cloud is looked into, not through a wall of it.)
            const float fade = std::clamp((glm::distance(p.Position, eye) - 1.5f) / 3.0f, 0.0f, 1.0f);
            if (fade <= 0.0f) continue;
            p.Size     = spacing * (0.45f + 0.2f * Hash01(i, 97u + k));
            p.Color    = glm::vec4(colour, std::clamp((0.015f + 0.1f * t * t) * settings.density * fade, 0.0f, 1.0f));
            p.Light    = glm::vec3(2.0f);  // its own light: the colour reads the same by day and by night
            p.Kind     = static_cast<float>(se::SceneRenderer::kParticleSmoke);
            p.Age      = 0.3f;
            p.Seed     = Hash01(i, 131u + k);
            p.Rotation = Hash01(i, 151u + k) * 6.2832f;
            puffs_.push_back(p);
        }
    }
    stats_.puffs = static_cast<int>(puffs_.size());
    if (stats_.min > stats_.max) stats_.min = stats_.max = 0.0f;
}

void SoundCloud::Fill(std::vector<se::SceneRenderer::ParticleData>& out) const { out.insert(out.end(), puffs_.begin(), puffs_.end()); }

}  // namespace loco
