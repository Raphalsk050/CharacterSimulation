// How sound changes on its way (se::acoustics, and the engine's voices and reverb that render it):
// the air by band against ISO 9613, the materials, bending round an edge; a voice's three bands and
// the EAX reverb measured in OpenAL's loopback mix. Nothing is heard. (docs/audio_realista.md)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include <engine/audio/AcousticField.h>
#include <engine/audio/Acoustics.h>
#include <engine/audio/Audio.h>
#include <engine/audio/AudioManager.h>
#include <engine/audio/AudioSystem.h>

#include "TestKit.h"
#include "app/SoundCloud.h"
#include "sim/Simulation.h"
#include "world/Level.h"
#include "world/SoundField.h"

using namespace kit;
using namespace loco;
namespace ac = se::acoustics;

namespace {

constexpr int kRate = 48000;

struct Device {
    bool ok = false;
    explicit Device(Report& r, se::HrtfMode hrtf = se::HrtfMode::Off) {
        se::AudioOptions o;
        o.voices = 8, o.loopback = true, o.loopbackRate = kRate, o.hrtf = hrtf;
        ok = se::AudioSystem::Initialise(o);
        r.True("OpenAL mixes into memory", ok);
    }
    ~Device() { se::AudioSystem::Destroy(); }
    se::AudioSystem* operator->() const { return se::AudioSystem::GetAudioSystem(); }
    se::AudioSystem& operator*() const { return *se::AudioSystem::GetAudioSystem(); }
};

// `seconds` of stereo, ten milliseconds at a time, Update after each.
std::vector<float> Mix(se::AudioSystem& a, float seconds, const std::function<void(float)>& frame = nullptr) {
    std::vector<float> lr;
    const int          block = kRate / 100;
    for (int k = 0; k * 0.01f < seconds - 1e-4f; ++k) {
        if (frame) frame(k * 0.01f);
        const size_t at = lr.size();
        lr.resize(at + static_cast<size_t>(block) * 2);
        a.Render(lr.data() + at, block);
        a.Update(0.01f);
    }
    return lr;
}

float Db(double x) { return static_cast<float>(20.0 * std::log10(std::max(x, 1e-12))); }

// A 4th-order Butterworth (two RBJ biquads), high- or low-pass, over a signal.
void Pass(std::vector<float>& x, bool high, float hz) {
    for (const float q : {0.5412f, 1.3066f}) {
        const float w = 6.2831853f * hz / kRate, cw = std::cos(w), al = std::sin(w) / (2.0f * q), a0 = 1.0f + al;
        const float b0 = (high ? 0.5f * (1.0f + cw) : 0.5f * (1.0f - cw)) / a0, b1 = (high ? -(1.0f + cw) : (1.0f - cw)) / a0;
        const float a1 = -2.0f * cw / a0, a2 = (1.0f - al) / a0;
        float       x1 = 0.0f, x2 = 0.0f, y1 = 0.0f, y2 = 0.0f;
        for (float& v : x) {
            const float y = b0 * v + b1 * x1 + b0 * x2 - a1 * y1 - a2 * y2;
            x2 = x1, x1 = v, y2 = y1, y1 = y, v = y;
        }
    }
}
double Rms(const std::vector<float>& x, size_t from = 0) {
    double s = 0.0;
    for (size_t i = from; i < x.size(); ++i) s += double(x[i]) * x[i];
    return x.size() > from ? std::sqrt(s / double(x.size() - from)) : 0.0;
}
// The level of a mix (both channels summed) between `lo` and `hi` Hz (0: no bound), after 0.1 s.
float BandLevel(const std::vector<float>& lr, float lo, float hi) {
    std::vector<float> x(lr.size() / 2);
    for (size_t i = 0; i < x.size(); ++i) x[i] = lr[i * 2] + lr[i * 2 + 1];
    if (lo > 0.0f) Pass(x, true, lo);
    if (hi > 0.0f) Pass(x, false, hi);
    return static_cast<float>(Rms(x, kRate / 10));
}
// The three bands of a mix, each a sixth of an octave either side of where its shelf is set (OpenAL's
// GAINLF at 250 Hz, GAINHF at 5 kHz: the gain given is the gain there).
ac::Bands BandLevels(const std::vector<float>& lr) { return {BandLevel(lr, 225.0f, 280.0f), BandLevel(lr, 900.0f, 1120.0f), BandLevel(lr, 4500.0f, 5600.0f)}; }

void AcousticsAir(Simulation&, Report& r) {
    // ISO 9613-2, table 2 (from ISO 9613-1): 10 C, 70% humidity, dB per km.
    const float hz[]   = {500.0f, 1000.0f, 2000.0f, 4000.0f, 8000.0f};
    const float want[] = {1.9f, 3.7f, 9.7f, 32.8f, 117.0f};
    for (int k = 0; k < 5; ++k) {
        const float got = 1000.0f * ac::AirAbsorptionDbPerMetre(hz[k], 10.0f, 70.0f);
        r.Near(("air at 10 C, 70%: " + std::to_string(static_cast<int>(hz[k])) + " Hz (ISO 9613-2 table 2)").c_str(), got, want[k], 0.04f * want[k] + 0.05f, "dB/km");
    }
    r.Near("air at 20 C, 50%: 1 kHz (ISO 9613-1 table)", 1000.0f * ac::AirAbsorptionDbPerMetre(1000.0f), 4.66f, 0.05f, "dB/km");
    r.True("drier air takes more of the high (8 kHz, 20% against 70%)", ac::AirAbsorptionDbPerMetre(8000.0f, 20.0f, 20.0f) > ac::AirAbsorptionDbPerMetre(8000.0f, 20.0f, 70.0f));
    const ac::Bands none = ac::AirGains(0.0f), behind = ac::AirGains(-5.0f), km = ac::AirGains(1000.0f);
    r.True("no way: nothing taken", none[0] == 1.0f && none[1] == 1.0f && none[2] == 1.0f);
    r.True("a way less than nothing: nothing taken", behind[0] == 1.0f && behind[2] == 1.0f);
    r.Near("a kilometre: the high (5 kHz) down", Db(km[ac::kHigh]), -44.2f, 1.0f, "dB");
    r.Near("... the low (250 Hz) nearly all there", Db(km[ac::kLow]), -1.3f, 0.3f, "dB");
    r.True("... less left the higher the band", km[0] > km[1] && km[1] > km[2]);
}

void AcousticsMaterials(Simulation&, Report& r) {
    const auto& m = ac::Materials();
    r.Near("materials", static_cast<float>(m.size()), 16.0f, 0.0f);
    r.True("the first is generic (the one for anything unknown)", m[0].name == "generic" && ac::MaterialAt(-1).name == "generic" && ac::MaterialAt(999).name == "generic");
    r.Near("no such material", static_cast<float>(ac::MaterialIndex("cheese")), -1.0f, 0.0f);
    const ac::Material& concrete = ac::MaterialAt(ac::MaterialIndex("concrete"));
    r.Near("concrete lets through the middle (Steam Audio)", concrete.transmission[ac::kMid], 0.002f, 1e-6f);
    r.True("carpet takes in more of the high than concrete", ac::MaterialAt(ac::MaterialIndex("carpet")).absorption[ac::kHigh] > concrete.absorption[ac::kHigh] * 5.0f);
    r.True("leaves let more through than glass, glass more than concrete",
           ac::MaterialAt(ac::MaterialIndex("foliage")).transmission[ac::kMid] > ac::MaterialAt(ac::MaterialIndex("glass")).transmission[ac::kMid] &&
               ac::MaterialAt(ac::MaterialIndex("glass")).transmission[ac::kMid] > concrete.transmission[ac::kMid]);
    bool sane = true;
    for (const auto& x : m)
        for (int b = 0; b < ac::kBands; ++b) sane = sane && x.absorption[b] >= 0.0f && x.absorption[b] <= 1.0f && x.transmission[b] >= 0.0f && x.transmission[b] <= 1.0f;
    r.True("every coefficient within 0..1", sane);
}

void AcousticsDiffraction(Simulation&, Report& r) {
    const ac::Bands graze = ac::DiffractionGains(0.0f), corner = ac::DiffractionGains(1.0f), deep = ac::DiffractionGains(50.0f), back = ac::DiffractionGains(-3.0f);
    r.Near("at the edge of the shadow: 4.8 dB down (Maekawa)", Db(graze[ac::kMid]), -4.77f, 0.05f, "dB");
    r.Near("round a corner 1 m longer: the low (Fresnel number 1.46)", Db(corner[ac::kLow]), -15.0f, 0.3f, "dB");
    r.Near("... the middle", Db(corner[ac::kMid]), -21.0f, 0.3f, "dB");
    r.True("... the low bends round best, the high worst", corner[0] > corner[1] && corner[1] > corner[2]);
    r.Near("deep in the shadow: no more than 25 dB down", Db(deep[ac::kLow]), -25.0f, 0.05f, "dB");
    r.True("a way shorter than the line (not possible): as at the edge", std::abs(back[1] - graze[1]) < 1e-6f);
}

// A voice's three bands, as mixed: white noise through BandFilter's one EFX filter.
void SoundDeviceBands(Simulation&, Report& r) {
    const glm::vec3 flat = se::AudioSystem::BandFilter(glm::vec3(1.0f)), dull = se::AudioSystem::BandFilter({1.0f, 1.0f, 0.1f});
    const glm::vec3 wall = se::AudioSystem::BandFilter({1.0f, 0.25f, 0.05f}), quiet = se::AudioSystem::BandFilter(glm::vec3(0.0f));
    r.True("flat: no filter", flat == glm::vec3(1.0f));
    r.True("the high at 0.1: the gain over 5 kHz 0.1", std::abs(dull.x - 1.0f) < 1e-6f && std::abs(dull.y - 1.0f) < 1e-6f && std::abs(dull.z - 0.1f) < 1e-6f);
    r.Near("through a wall (low 1, middle 0.25): gain halfway in dB", Db(wall.x), -6.02f, 0.05f, "dB");
    r.True("... the high from there", std::abs(wall.z - 0.05f / wall.x) < 1e-5f);
    r.True("nothing let through: nothing", quiet == glm::vec3(0.0f));
    r.True("over 1 and under 0: held within", se::AudioSystem::BandFilter({2.0f, -1.0f, 3.0f}).x <= 1.0f);
    r.True("the low-pass is on the high", std::abs(se::AudioSystem::BandFilter(glm::vec3(1.0f), 0.2f).z - 0.2f) < 1e-6f);

    Device d(r);
    if (!d.ok) return;
    d->SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    se::PcmData pcm;
    pcm.channels = 1, pcm.sampleRate = kRate;
    pcm.samples.resize(kRate);
    uint32_t seed = 7u;
    for (auto& v : pcm.samples) seed = seed * 1664525u + 1013904223u, v = static_cast<int16_t>(static_cast<int32_t>(seed >> 16) - 32768) / 4;
    const se::AudioClip* noise = se::AudioManager::FromPcm("t/noise", pcm);
    float top = 0.0f;  // over 12 kHz, the last mix
    auto  levels = [&](const glm::vec3& bands) {
        se::SoundDesc s;
        s.clip = noise, s.position = {0.0f, 0.0f, -1.0f}, s.attenuate = false, s.loop = true, s.bands = bands, s.reverbSend = 0.0f;
        const se::SoundId id = d->Play(s);
        const auto        lr = Mix(*d, 0.6f);
        d->Stop(id);
        Mix(*d, 0.05f);
        top = BandLevel(lr, 12000.0f, 0.0f);
        return BandLevels(lr);
    };
    const ac::Bands open = levels(glm::vec3(1.0f));
    const float     openTop = top;
    const ac::Bands topless = levels({1.0f, 1.0f, 0.1f});
    const float     toplessTop = top;
    const ac::Bands bassless = levels({0.1f, 1.0f, 1.0f}), none = levels(glm::vec3(0.0f));
    std::printf("##   noise by band (dB against flat): high 0.1 -> %.1f %.1f %.1f (over 12 kHz %.1f); low 0.1 -> %.1f %.1f %.1f\n", Db(topless[0] / open[0]),
                Db(topless[1] / open[1]), Db(topless[2] / open[2]), Db(toplessTop / openTop), Db(bassless[0] / open[0]), Db(bassless[1] / open[1]), Db(bassless[2] / open[2]));
    r.Near("the high at 0.1: round 5 kHz down 20 dB", Db(topless[2] / open[2]), -20.0f, 3.0f, "dB");
    r.Near("... over 12 kHz the shelf goes on down, to 0.1 squared (OpenAL Soft's shelf)", Db(toplessTop / openTop), -40.0f, 6.0f, "dB");
    r.Max("... the low untouched", std::abs(Db(topless[0] / open[0])), 1.0f, "dB");
    r.Near("the low at 0.1: round 250 Hz down 20 dB", Db(bassless[0] / open[0]), -20.0f, 3.0f, "dB");
    r.Max("... the high untouched", std::abs(Db(bassless[2] / open[2])), 1.0f, "dB");
    r.Max("all bands at 0: silence", none.Max(), 1e-5f);
    // Changed while it plays (a car going behind a wall).
    se::SoundDesc s;
    s.clip = noise, s.position = {0.0f, 0.0f, -1.0f}, s.attenuate = false, s.loop = true, s.reverbSend = 0.0f;
    const se::SoundId id     = d->Play(s);
    const auto        before = BandLevels(Mix(*d, 0.4f));
    d->SetBands(id, {1.0f, 1.0f, 0.1f}, glm::vec3(1.0f));
    const auto after = BandLevels(Mix(*d, 0.4f));
    d->Stop(id);
    r.Near("bands set while playing: the high goes down", Db(after[2] / before[2]), -20.0f, 3.0f, "dB");
}

// Where the EAX reverb's reflections come from, in stereo or through the HRTF. (OpenAL Soft's
// first-order path took the pan matrix the wrong way round and left them centred: fixed in the
// engine's copy, engine/third_party/openal/alc/effects/reverb.cpp.)
void EaxPan(Report& r, se::HrtfMode mode, const char* how) {
    Device d(r, mode);
    if (!d.ok) return;
    r.True("an EAX reverb (OpenAL Soft)", d->EaxReverb());
    d->SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    se::PcmData pcm;
    pcm.channels = 1, pcm.sampleRate = kRate;
    pcm.samples.resize(kRate / 100);  // 10 ms of 1 kHz
    for (size_t i = 0; i < pcm.samples.size(); ++i) pcm.samples[i] = static_cast<int16_t>(std::lround(0.6f * 32767.0f * std::sin(6.2831853f * 1000.0f * static_cast<float>(i) / kRate)));
    const se::AudioClip* click = se::AudioManager::FromPcm("t/click", pcm);
    // Right over left in what the reverberation gives back of a click straight ahead, its
    // reflections panned `pan`.
    auto side = [&](const glm::vec3& pan) {
        se::ReverbDesc room;
        room.gain = 1.0f, room.decayTime = 0.4f, room.reflectionsGain = 3.0f, room.reflectionsDelay = 0.03f, room.lateGain = 0.0f, room.reflectionsPan = pan;
        d->SetReverb(room, true);
        Mix(*d, 0.05f);
        // (Only what it sends to the reverberation: its own way to the ear shut.)
        se::SoundDesc s;
        s.clip = click, s.position = {0.0f, 0.0f, -2.0f}, s.attenuate = false, s.bands = glm::vec3(0.0f), s.sendBands = glm::vec3(1.0f), s.reverbSend = 1.0f;
        d->Play(s);
        const auto lr = Mix(*d, 0.3f);
        Mix(*d, 1.0f);
        double L = 0.0, R = 0.0;
        for (size_t i = 0; i * 2 + 1 < lr.size(); ++i) L += lr[i * 2] * lr[i * 2], R += lr[i * 2 + 1] * lr[i * 2 + 1];
        return static_cast<float>(10.0 * std::log10(std::max(R, 1e-20) / std::max(L, 1e-20)));
    };
    const float centre = side(glm::vec3(0.0f)), right = side({1.0f, 0.0f, 0.0f}), left = side({-1.0f, 0.0f, 0.0f});
    std::printf("##   reflections (%s), right over left: all round %.1f dB, panned right %.1f dB, left %.1f dB\n", how, centre, right, left);
    // (One click: the reverb's four lines differ a little each side, a dB or two.)
    r.Max((std::string(how) + ": reflections all round, about as much left as right").c_str(), std::abs(centre), 3.0f, "dB");
    r.Min((std::string(how) + ": reflections from the right, louder right").c_str(), right, 3.0f, "dB");
    r.Max((std::string(how) + ": reflections from the left, louder left").c_str(), left, -3.0f, "dB");
}

// The EAX reverb: where its reflections come from, and how it moves when told every frame.
void SoundDeviceEax(Simulation&, Report& r) {
    EaxPan(r, se::HrtfMode::Off, "stereo");
    EaxPan(r, se::HrtfMode::On, "HRTF");
    Device d(r);
    if (!d.ok) return;

    // Told every frame, a little different each time: sent seldom. A big change: there within a second.
    se::ReverbDesc a;
    a.gain = 0.3f, a.decayTime = 1.0f;
    d->SetReverb(a, true);
    const int sent = d->ReverbSends();
    Mix(*d, 1.0f, [&](float t) {
        se::ReverbDesc b = a;
        b.decayTime      = 1.0f + 0.002f * std::sin(t * 40.0f);  // (a camera bobbing in a room)
        d->SetReverb(b);
    });
    r.Max("a room told every 10 ms, moving 0.2%: sent to OpenAL", static_cast<float>(d->ReverbSends() - sent), 1.0f);
    se::ReverbDesc hall = a;
    hall.decayTime      = 4.0f, hall.gain = 0.6f;
    d->SetReverb(hall);
    r.Near("a new room: not at once", d->GetReverb().decayTime, 1.0f, 0.01f, "s");
    const int before = d->ReverbSends();
    Mix(*d, 0.25f);
    r.Min("... a quarter of a second on: most of the way", d->GetReverb().decayTime, 2.5f, "s");
    Mix(*d, 1.5f);
    r.Near("... after 1.75 s: there (within half a percent)", d->GetReverb().decayTime, 4.0f, 0.02f, "s");
    r.Max("... sent in steps, not every frame (25 frames a quarter second)", static_cast<float>(d->ReverbSends() - before), 60.0f);
    const int settled = d->ReverbSends();
    Mix(*d, 0.5f);
    r.Near("... and then not again", static_cast<float>(d->ReverbSends() - settled), 0.0f, 0.0f);
}

// ---- The bake (se::acoustics::Field), over boxes whose rays are worked out exactly. ----

struct Boxes {
    struct B {
        glm::vec3 lo, hi;
        int       material;
    };
    std::vector<B> list;
    void Add(const glm::vec3& lo, const glm::vec3& hi, const char* material) { list.push_back({lo, hi, std::max(ac::MaterialIndex(material), 0)}); }
    // A closed room, inside from lo to hi, its walls, floor and ceiling `t` thick.
    void Room(const glm::vec3& lo, const glm::vec3& hi, float t, const char* walls, const char* floor) {
        Add({lo.x - t, lo.y - t, lo.z - t}, {hi.x + t, lo.y, hi.z + t}, floor);
        Add({lo.x - t, hi.y, lo.z - t}, {hi.x + t, hi.y + t, hi.z + t}, walls);
        Add({lo.x - t, lo.y, lo.z - t}, {lo.x, hi.y, hi.z + t}, walls);
        Add({hi.x, lo.y, lo.z - t}, {hi.x + t, hi.y, hi.z + t}, walls);
        Add({lo.x, lo.y, lo.z - t}, {hi.x, hi.y, lo.z}, walls);
        Add({lo.x, lo.y, hi.z}, {hi.x, hi.y, hi.z + t}, walls);
    }
    bool Inside(const glm::vec3& p) const {
        for (const B& b : list)
            if (p.x > b.lo.x && p.x < b.hi.x && p.y > b.lo.y && p.y < b.hi.y && p.z > b.lo.z && p.z < b.hi.z) return true;
        return false;
    }
    // As the physics' rays: a box the ray starts inside is not seen.
    ac::RayFn Rays() const {
        return [this](const glm::vec3& from, const glm::vec3& dir, float maxDist, int ignore, ac::Hit& hit) {
            float     best  = maxDist;
            int       found = -1;
            glm::vec3 n(0.0f);
            for (size_t i = 0; i < list.size(); ++i) {
                if (static_cast<int>(i) == ignore) continue;
                const B& b    = list[i];
                float    t0   = -1e30f, t1 = 1e30f, sign = 0.0f;
                int      axis = -1;
                bool     miss = false;
                for (int k = 0; k < 3 && !miss; ++k) {
                    if (std::abs(dir[k]) < 1e-12f) {
                        miss = from[k] <= b.lo[k] || from[k] >= b.hi[k];
                        continue;
                    }
                    float a = (b.lo[k] - from[k]) / dir[k], c = (b.hi[k] - from[k]) / dir[k], s = -1.0f;
                    if (a > c) std::swap(a, c), s = 1.0f;
                    if (a > t0) t0 = a, axis = k, sign = s;
                    t1 = std::min(t1, c);
                }
                if (miss || axis < 0 || t0 > t1 || t0 < 0.0f || t0 >= best) continue;
                best = t0, found = static_cast<int>(i), n = glm::vec3(0.0f), n[axis] = sign;
            }
            if (found < 0) return false;
            hit.distance = best, hit.normal = n, hit.material = list[static_cast<size_t>(found)].material, hit.body = found;
            return true;
        };
    }
};

ac::Field BakeTimed(const Boxes& w, const ac::BakeSettings& s, const char* what) {
    std::string     report;
    const ac::Field f = ac::Field::Bake(w.Rays(), s, &report);
    std::printf("##   %s: %s\n", what, report.c_str());
    return f;
}

// The probes inside the room's floor area at an ear's height, averaged.
ac::Probe RoomMean(const ac::Field& f, const glm::vec3& lo, const glm::vec3& hi, int* count = nullptr) {
    ac::Probe m;
    m.t60 = m.early = m.late = ac::Bands::All(0.0f);
    int n = 0;
    for (const ac::Probe& p : f.Probes()) {
        if (p.pos.x < lo.x || p.pos.x > hi.x || p.pos.z < lo.z || p.pos.z > hi.z || std::abs(p.pos.y - (lo.y + 1.6f)) > 0.05f) continue;
        m.t60 += p.t60, m.early += p.early, m.late += p.late, m.open += p.open, m.firstDelay += p.firstDelay, m.meanFree += p.meanFree, m.echoDelay += p.echoDelay;
        ++n;
    }
    if (n > 0) {
        const float k = 1.0f / static_cast<float>(n);
        m.t60 = m.t60 * k, m.early = m.early * k, m.late = m.late * k, m.open *= k, m.firstDelay *= k, m.meanFree *= k, m.echoDelay *= k;
    }
    if (count) *count = n;
    return m;
}

// Eyring's T60 (s) of a box room, its surfaces' areas and absorptions in one band, with the air.
float Eyring(float V, const std::vector<std::pair<float, float>>& areaAbsorption, float hz) {
    float S = 0.0f, A = 0.0f;
    for (const auto& [s, a] : areaAbsorption) S += s, A += s * a;
    const float m = ac::AirAbsorptionDbPerMetre(hz) * 0.2302585f;  // energy, nepers a metre
    return 0.161f * V / (-S * std::log(1.0f - A / S) + 4.0f * m * V);
}

void AcousticsBakeRoom(Simulation&, Report& r) {
    // A bare concrete room, 10 x 4 x 8 m inside, 30 cm walls.
    const glm::vec3 lo(0.0f), hi(10.0f, 4.0f, 8.0f);
    Boxes           w;
    w.Room(lo, hi, 0.3f, "concrete", "concrete");
    ac::BakeSettings s;
    s.min = {-0.25f, -1.0f, -0.25f}, s.max = {11.0f, 6.0f, 9.0f}, s.spacing = 2.5f, s.rays = 1024, s.bounces = 48;
    const ac::Field f = BakeTimed(w, s, "concrete room");
    int inside = 0, roof = 0, odd = 0, walled = 0;
    for (const ac::Probe& p : f.Probes()) {
        if (w.Inside(p.pos)) ++walled;
        if (std::abs(p.pos.y - 1.6f) < 0.01f && p.pos.x > 0 && p.pos.x < 10 && p.pos.z > 0 && p.pos.z < 8) ++inside;
        else if (std::abs(p.pos.y - 5.9f) < 0.01f) ++roof;
        else ++odd;
    }
    std::printf("##   probes: %d in the room, %d on its roof, %d elsewhere, %d inside a wall\n", inside, roof, odd, walled);
    r.Near("probes in the room, 1.6 m over its floor (4 x 3 cells, a metre or more off the walls)", static_cast<float>(inside), 12.0f, 0.0f);
    r.Near("... and on its roof (one can stand there)", static_cast<float>(roof), 12.0f, 0.0f);
    r.Near("none inside a wall, a floor or the roof", static_cast<float>(walled + odd), 0.0f, 0.0f);
    // The first reflection: off the nearest surface, there and back.
    float worst = 0.0f;
    for (const ac::Probe& p : f.Probes()) {
        if (std::abs(p.pos.y - 1.6f) > 0.01f) continue;
        const float d = std::min({p.pos.x, 10.0f - p.pos.x, p.pos.z, 8.0f - p.pos.z, 1.6f, 2.4f});
        worst         = std::max(worst, std::abs(p.firstDelay - 2.0f * d / 343.0f));
    }
    r.Max("the first reflection: off the nearest surface, at each probe", 1000.0f * worst, 0.5f, "ms");

    int             n = 0;
    const ac::Probe m = RoomMean(f, lo, hi, &n);
    const float     V = 320.0f;
    const std::vector<std::pair<float, float>> lowA = {{304.0f, 0.05f}}, midA = {{304.0f, 0.07f}}, highA = {{304.0f, 0.08f}};
    const float eLow = Eyring(V, lowA, 250.0f), eMid = Eyring(V, midA, 1000.0f), eHigh = Eyring(V, highA, 5000.0f);
    std::printf("##   T60 low/mid/high %.2f %.2f %.2f s (Eyring %.2f %.2f %.2f); early %.2f late %.2f; first reflection %.1f ms; mean free %.2f m\n", m.t60[0], m.t60[1],
                m.t60[2], eLow, eMid, eHigh, m.early[1], m.late[1], 1000.0f * m.firstDelay, m.meanFree);
    r.Near("T60 in the middle against Eyring's", m.t60[ac::kMid], eMid, 0.1f * eMid, "s");
    r.Near("... the low", m.t60[ac::kLow], eLow, 0.1f * eLow, "s");
    r.Near("... the high (the air takes more there)", m.t60[ac::kHigh], eHigh, 0.12f * eHigh, "s");
    r.Near("the mean free way: 4 V / S", m.meanFree, 4.0f * V / 304.0f, 0.4f, "m");
    // The reverberant energy against the direct a metre off, in a diffuse room: 16 pi / R.
    const float R = 304.0f * 0.07f / 0.93f;
    r.Near("the reverberant level (early and late) against 16 pi / R", Db(std::sqrt(m.early[1] + m.late[1])), Db(std::sqrt(16.0f * 3.14159f / R)), 3.0f, "dB");
    r.Max("a closed room: no sky", m.open, 0.0f);
    r.Max("no distinct echo in a room", m.echoDelay, 0.0f);

    const se::ReverbDesc rv = ac::ReverbFor(m, {0.0f, 0.0f, -1.0f}, {0.0f, 1.0f, 0.0f});
    r.Near("its reverb: decay as the middle T60", rv.decayTime, m.t60[ac::kMid], 0.01f, "s");
    r.Min("... loud", rv.gain, 0.4f);

    // The same again: the same rays (one seed a probe, whatever thread bakes it).
    const ac::Field again = ac::Field::Bake(w.Rays(), s);
    bool            same  = again.Probes().size() == f.Probes().size();
    for (size_t i = 0; same && i < f.Probes().size(); ++i) same = again.Probes()[i].t60[1] == f.Probes()[i].t60[1] && again.Probes()[i].late[1] == f.Probes()[i].late[1];
    r.True("baked twice: the same to the bit", same);

    // Saved and read back; another key, a cut file: not read.
    const std::string path = (std::filesystem::temp_directory_path() / "loco_acoustics_test.bin").string();
    r.True("saved", f.Save(path, 42u));
    ac::Field back;
    r.True("read back with its key", back.Load(path, 42u) && back.Probes().size() == f.Probes().size() && back.Links().size() == f.Links().size() &&
                                         back.Probes().front().t60[1] == f.Probes().front().t60[1]);
    ac::Field other;
    r.True("another key: not read", !other.Load(path, 43u) && other.Empty());
    std::filesystem::resize_file(path, std::filesystem::file_size(path) / 2);
    ac::Field cut;
    r.True("a cut file: not read", !cut.Load(path, 42u) && cut.Empty());
    std::filesystem::remove(path);
    ac::Field none;
    r.True("no file: not read", !none.Load(path, 42u));
}

void AcousticsBakeCarpet(Simulation&, Report& r) {
    // The same room with a carpet on its floor.
    const glm::vec3 lo(0.0f), hi(10.0f, 4.0f, 8.0f);
    Boxes           bare, soft;
    bare.Room(lo, hi, 0.3f, "concrete", "concrete");
    soft.Room(lo, hi, 0.3f, "concrete", "carpet");
    ac::BakeSettings s;
    s.min = {-0.25f, -1.0f, -0.25f}, s.max = {11.0f, 6.0f, 9.0f}, s.spacing = 2.5f, s.rays = 1024, s.bounces = 48;
    const ac::Probe a = RoomMean(BakeTimed(bare, s, "bare"), lo, hi), b = RoomMean(BakeTimed(soft, s, "carpet"), lo, hi);
    const float     eMid = Eyring(320.0f, {{80.0f, 0.69f}, {224.0f, 0.07f}}, 1000.0f), eLow = Eyring(320.0f, {{80.0f, 0.24f}, {224.0f, 0.05f}}, 250.0f);
    std::printf("##   carpet: T60 low/mid/high %.2f %.2f %.2f s (Eyring low %.2f mid %.2f); bare %.2f %.2f %.2f\n", b.t60[0], b.t60[1], b.t60[2], eLow, eMid, a.t60[0], a.t60[1],
                a.t60[2]);
    r.Near("a carpeted floor: T60 in the middle against Eyring's", b.t60[ac::kMid], eMid, 0.15f * eMid, "s");
    r.Near("... the low", b.t60[ac::kLow], eLow, 0.15f * eLow, "s");
    r.True("shorter than bare in every band", b.t60[0] < a.t60[0] && b.t60[1] < a.t60[1] && b.t60[2] < a.t60[2]);
    r.True("... the low rings longest (carpet takes little of it)", b.t60[0] > b.t60[1] && b.t60[0] > b.t60[2]);
    r.Max("... and quieter", b.late[ac::kMid], 0.5f * a.late[ac::kMid]);
}

void AcousticsBakeOpen(Simulation&, Report& r) {
    // An asphalt yard 200 m across, nothing on it; then a facade 30 m off.
    Boxes yard;
    yard.Add({-100.0f, -0.3f, -100.0f}, {100.0f, 0.0f, 100.0f}, "asphalt");
    ac::BakeSettings s;
    s.min = {-6.0f, -1.0f, -6.0f}, s.max = {6.0f, 3.0f, 6.0f}, s.spacing = 3.0f, s.rays = 1024;
    const ac::Probe open = RoomMean(BakeTimed(yard, s, "open yard"), {-6.0f, 0.0f, -6.0f}, {6.0f, 3.0f, 6.0f});
    std::printf("##   open: sky %.2f, early %.3f, late %.4f, T60 %.2f s, echo %.0f ms\n", open.open, open.early[1], open.late[1], open.t60[1], 1000.0f * open.echoDelay);
    r.Min("the open: all sky", open.open, 0.98f);
    r.Max("... nothing after 80 ms", open.late[ac::kMid], 0.002f);
    r.Max("... rings for nothing", open.t60[ac::kMid], 0.3f, "s");
    r.Max("... its reverb hardly there", ac::ReverbFor(open, {0, 0, -1}, {0, 1, 0}).gain, 0.2f);
    r.Max("... no echo", open.echoDelay, 0.0f);

    Boxes street = yard;
    street.Add({-30.0f, 0.0f, 30.0f}, {30.0f, 20.0f, 31.0f}, "concrete");
    const ac::Field f = BakeTimed(street, s, "yard with a facade");
    int             echoes = 0, standing = 0;
    float           worst  = 0.0f;
    for (const ac::Probe& p : f.Probes()) {
        if (std::abs(p.pos.y - 1.6f) > 0.05f) continue;
        ++standing;
        const float want = 2.0f * (30.0f - p.pos.z) / 343.0f;
        if (p.echoDelay > 0.0f) ++echoes, worst = std::max(worst, std::abs(p.echoDelay - want));
    }
    std::printf("##   facade 30 m off: %d of %d probes hear its echo, worst %.1f ms off 2 d / c\n", echoes, standing, 1000.0f * worst);
    r.Near("a facade 30 m off: every probe hears its echo", static_cast<float>(echoes), static_cast<float>(standing), 0.0f);
    r.Max("... when sound takes there and back", 1000.0f * worst, 15.0f, "ms");
}

// Two rooms side by side, a door between them; the probes' links, the way round, the wall.
// Two concrete rooms side by side, 6 x 6 m and 3 m high, the wall between them at x 6 to 6.3 with
// a door from z 4 to 5, 2.2 m high (shut: a concrete slab in it).
Boxes TwoRooms(bool open) {
    Boxes       w;
    const float t = 0.3f;
    w.Add({-t, -t, -t}, {12.3f + t, 0.0f, 6.0f + t}, "concrete");  // floor
    w.Add({-t, 3.0f, -t}, {12.3f + t, 3.0f + t, 6.0f + t}, "concrete");  // roof
    w.Add({-t, 0.0f, -t}, {0.0f, 3.0f, 6.0f + t}, "concrete");
    w.Add({12.3f, 0.0f, -t}, {12.3f + t, 3.0f, 6.0f + t}, "concrete");
    w.Add({0.0f, 0.0f, -t}, {12.3f, 3.0f, 0.0f}, "concrete");
    w.Add({0.0f, 0.0f, 6.0f}, {12.3f, 3.0f, 6.0f + t}, "concrete");
    w.Add({6.0f, 0.0f, 0.0f}, {6.3f, 3.0f, 4.0f}, "concrete");
    w.Add({6.0f, 0.0f, 5.0f}, {6.3f, 3.0f, 6.0f}, "concrete");
    w.Add({6.0f, 2.2f, 4.0f}, {6.3f, 3.0f, 5.0f}, "concrete");
    if (!open) w.Add({6.0f, 0.0f, 4.0f}, {6.3f, 2.2f, 5.0f}, "concrete");
    return w;
}
ac::BakeSettings TwoRoomsSettings() {
    ac::BakeSettings s;
    s.min = {-1.0f, -1.0f, -1.0f}, s.max = {13.5f, 5.0f, 7.5f}, s.spacing = 1.5f, s.rays = 256, s.bounces = 24;
    return s;
}

void AcousticsBakeRooms(Simulation&, Report& r) {
    const Boxes            w = TwoRooms(true);
    const ac::BakeSettings s = TwoRoomsSettings();
    const ac::Field f   = BakeTimed(w, s, "two rooms and a door");
    const auto      ray = w.Rays();

    // No link straight through the wall.
    int through = 0, across = 0;
    for (const ac::Probe& p : f.Probes())
        for (uint32_t k = p.firstLink; k < p.firstLink + p.links; ++k) {
            const glm::vec3 q = f.Probes()[f.Links()[k].to].pos;
            if ((p.pos.x < 6.0f) != (q.x < 6.0f) && std::abs(p.pos.y - q.y) < 0.1f && p.pos.y < 2.0f) {
                ++across;
                // Where it crosses the wall's plane: in the door.
                const float u = (6.15f - p.pos.x) / (q.x - p.pos.x), z = p.pos.z + (q.z - p.pos.z) * u;
                if (z < 4.0f || z > 5.0f) ++through;
            }
        }
    std::printf("##   links across the wall: %d, through it (not the door): %d\n", across, through);
    r.Min("the rooms are linked (through the door)", static_cast<float>(across), 1.0f);
    r.Near("no link through the wall", static_cast<float>(through), 0.0f, 0.0f);

    const glm::vec3 a(1.5f, 1.6f, 1.0f), b(10.8f, 1.6f, 1.0f);
    const auto      way = f.Way(a, b, ray);
    std::printf("##   the way round: found %d, %.2f m against %.2f straight, %zu points:", way.found ? 1 : 0, way.length, glm::distance(a, b), way.points.size());
    for (const glm::vec3& p : way.points) std::printf(" (%.2f %.2f %.2f)", p.x, p.y, p.z);
    std::printf("\n");
    r.True("a way round the wall", way.found && way.points.size() >= 3);
    bool byDoor = way.found;
    for (size_t i = 1; i + 1 < way.points.size(); ++i) byDoor = byDoor && way.points[i].z > 3.6f && way.points[i].z < 5.4f && way.points[i].x > 4.5f && way.points[i].x < 7.8f;
    r.True("... its corners at the door", byDoor);
    // By the door's near jamb: a to (6.15, 1.6, 4) and on to b, at most.
    const glm::vec3 jamb(6.15f, 1.6f, 4.0f);
    r.Max("... as short as round the jamb, near enough", way.length, glm::distance(a, jamb) + glm::distance(jamb, b) + 0.6f, "m");
    r.Min("... longer than the straight line", way.length, glm::distance(a, b) + 0.5f, "m");
    const auto seen = f.Way(a, a + glm::vec3(3.0f, 0.0f, 2.0f), ray);
    r.True("a way in the open: the straight line", seen.found && seen.points.size() == 2);
    const auto shut = f.Way(a, {30.0f, 1.6f, 1.0f}, ray, 5.0f);
    r.True("no way within 5 m: none", !shut.found);

    int             crossed = 0;
    const ac::Bands wall    = ac::Through(a, b, ray, &crossed);
    r.Near("straight through: one wall", static_cast<float>(crossed), 1.0f, 0.0f);
    r.Near("... concrete lets 0.002 of the middle through", wall[ac::kMid], 0.002f, 1e-6f);
    int             none  = 0;
    const ac::Bands clear = ac::Through(a, a + glm::vec3(2.0f, 0.0f, 0.0f), ray, &none);
    r.True("nothing between: all through", none == 0 && clear[0] == 1.0f && clear[1] == 1.0f && clear[2] == 1.0f);

    // Round a point by the wall, only the probes on its own side.
    bool sameSide = true;
    for (const auto& n : f.Around({5.6f, 1.6f, 1.0f}, ray)) sameSide = sameSide && f.Probes()[static_cast<size_t>(n.probe)].pos.x < 6.0f;
    r.True("the probes round a point by the wall: its own side only", sameSide);
}

float Db(float energy) { return 10.0f * std::log10(std::max(energy, 1e-30f)); }

// The probe nearest a point.
int NearestProbe(const ac::Field& f, const glm::vec3& at) {
    int   best = -1;
    float d    = 1e9f;
    for (size_t i = 0; i < f.Probes().size(); ++i)
        if (glm::distance(f.Probes()[i].pos, at) < d) d = glm::distance(f.Probes()[i].pos, at), best = static_cast<int>(i);
    return best;
}

void AcousticsSpread(Simulation&, Report& r) {
    // A sound in one room, heard at every probe: straight in its own room, round through the door
    // in the other (longer, its top end lost to the edge), and through the wall (next to nothing).
    const Boxes     w = TwoRooms(true);
    const ac::Field f = BakeTimed(w, TwoRoomsSettings(), "two rooms and a door");
    const auto      ray = w.Rays();
    const glm::vec3 src(1.5f, 1.6f, 1.0f);
    const auto      t0  = std::chrono::steady_clock::now();
    const auto      got = f.Spread(src, ray);
    r.Info("spread over the probes", std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count(), "ms");
    r.True("one arrival a probe", got.size() == f.Probes().size());

    int   own = 0, unseen = 0;
    float worst = 0.0f;
    for (size_t i = 0; i < got.size(); ++i) {
        const glm::vec3 p = f.Probes()[i].pos;
        if (p.x > 5.5f || p.y > 2.0f) continue;
        ++own;
        if (!got[i].seen) {
            ++unseen;
            continue;
        }
        const float d    = std::max(glm::distance(src, p), 1.0f);
        const float want = ac::AirGains(d)[ac::kMid] * ac::AirGains(d)[ac::kMid] / (d * d);
        worst            = std::max(worst, std::abs(Db(got[i].energy[ac::kMid]) - Db(want)));
    }
    r.Min("probes in its own room", static_cast<float>(own), 10.0f);
    r.Near("... all of them see it", static_cast<float>(unseen), 0.0f, 0.0f);
    r.Near("... the level there: the distance and the air alone (dB off, worst)", worst, 0.0f, 0.01f, "dB");

    // In the other room, by the far wall.
    const int k = NearestProbe(f, {10.8f, 1.6f, 1.0f});
    r.True("a probe in the other room", k >= 0 && f.Probes()[static_cast<size_t>(k)].pos.x > 6.3f);
    if (k < 0) return;
    const ac::Field::Arrival& a = got[static_cast<size_t>(k)];
    const glm::vec3           q = f.Probes()[static_cast<size_t>(k)].pos;
    const auto                way = f.Way(src, q, ray);
    std::printf("##   across the wall: way %.2f m (Way %.2f), %.2f longer than straight; round %.1f / %.1f / %.1f dB, through %.1f dB\n", a.length, way.length, a.extra,
                Db(a.round[0]), Db(a.round[1]), Db(a.round[2]), Db(a.through[1]));
    r.True("... not seen, reached round", !a.seen && a.reached);
    r.Near("... the way as long as Way's, within 10%", a.length / std::max(way.length, 1e-3f), 1.0f, 0.1f);
    r.Min("... longer than the straight line", a.extra, 1.0f, "m");
    const float d        = glm::distance(src, q);
    const float straight = ac::AirGains(d)[ac::kMid] * ac::AirGains(d)[ac::kMid] / (d * d);
    r.Max("... quieter than straight at that distance", Db(a.round[ac::kMid]) - Db(straight), -6.0f, "dB");
    r.True("... the low end bends round more than the top", a.round[ac::kLow] > 2.0f * a.round[ac::kHigh]);
    // (Concrete lets -54 dB through; the edge of the door takes some 26 dB off the way round.)
    r.Max("... through the wall: far under the way round", Db(a.through[ac::kMid]) - Db(a.round[ac::kMid]), -20.0f, "dB");
    r.Near("... the whole of it, round and through", a.energy[ac::kMid], a.round[ac::kMid] + a.through[ac::kMid], 1e-12f);

    // The door shut: nothing round, only through the concrete.
    const Boxes     shut = TwoRooms(false);
    const ac::Field g    = BakeTimed(shut, TwoRoomsSettings(), "two rooms, the door shut");
    const auto      shutRay = shut.Rays();
    const auto      closed  = g.Spread(src, shutRay);
    const int       m       = NearestProbe(g, {10.8f, 1.6f, 1.0f});
    if (m >= 0) {
        const ac::Field::Arrival& b    = closed[static_cast<size_t>(m)];
        const float               dm   = glm::distance(src, g.Probes()[static_cast<size_t>(m)].pos);
        const float               tr   = ac::MaterialAt(ac::MaterialIndex("concrete")).transmission[ac::kMid] * ac::AirGains(dm)[ac::kMid];
        const float               want = tr * tr / (dm * dm);
        std::printf("##   the door shut: round %d, through %.1f dB (want %.1f)\n", b.reached ? 1 : 0, Db(b.through[ac::kMid]), Db(want));
        r.True("the door shut: no way round", !b.reached && b.round[ac::kMid] == 0.0f);
        r.Near("... through one concrete wall (dB)", Db(b.energy[ac::kMid]), Db(want), 0.05f, "dB");
    }

    // Off the path.
    const auto near5 = f.Spread(src, ray, 5.0f);
    r.True("no further than 5 m: the other room not reached round", !near5[static_cast<size_t>(k)].reached);
    ac::Field none;
    r.True("an empty field: nothing", none.Spread(src, ray).empty());
    const auto away  = f.Spread({60.0f, 1.6f, 60.0f}, ray);  // far from every probe
    int        round = 0;
    for (const auto& x : away) round += x.reached ? 1 : 0;
    r.Near("a sound far from every probe: none reached round", static_cast<float>(round), 0.0f, 0.0f);
}

void AcousticsCloud(Simulation& sim, Report& r) {
    // The cloud that draws the bake (app/SoundCloud) over the test level, without a window.
    SoundField field;
    std::string report;
    r.True("the level's acoustics (from the cache, or baked)", field.Build(sim, &report));
    std::printf("##   %s\n", report.c_str());
    const Level&    L     = sim.GetLevel();
    const glm::vec3 mouth = L.playerSpawn + glm::vec3(0.0f, 1.6f, 0.0f), eye = mouth + glm::vec3(0.0f, 2.0f, -4.0f);
    const auto&     probes = field.Field().Probes();

    SoundCloud cloud;
    cloud.Update(field, sim, mouth, eye);
    std::vector<se::SceneRenderer::ParticleData> drawn;
    cloud.Fill(drawn);
    r.True("off: nothing drawn", drawn.empty() && cloud.GetStats().puffs == 0);

    cloud.SetMode(SoundCloud::Mode::Source);
    auto t0 = std::chrono::steady_clock::now();
    for (int frame = 0; frame < 12; ++frame) cloud.Update(field, sim, mouth, eye);  // (puffs are looked at a few thousand a frame)
    r.Info("12 frames of it", std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count(), "ms");
    t0 = std::chrono::steady_clock::now();
    cloud.Update(field, sim, mouth, eye);
    r.Info("a frame once settled", std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count(), "ms");
    const SoundCloud::Stats st = cloud.GetStats();
    std::printf("##   source: %d probes drawn, %d puffs, %.1f .. %.1f dB, spread %.1f ms, %d reached\n", st.probes, st.puffs, st.min, st.max, st.spreadMs, st.reached);
    r.True("a sound at the start: puffs drawn", st.puffs > 100 && st.puffs <= 9000);
    drawn.clear();
    cloud.Fill(drawn);
    r.True("... all of them given to the renderer", static_cast<int>(drawn.size()) == st.puffs);
    bool fine = true;
    for (const auto& p : drawn) {
        const float flat = glm::length(glm::vec2(p.Position.x - eye.x, p.Position.z - eye.z));
        fine = fine && flat < cloud.settings.radius + 3.0f && p.Color.a > 0.0f && p.Color.a <= 1.0f &&
               p.Kind == static_cast<float>(se::SceneRenderer::kParticleSmoke) && std::isfinite(p.Position.x);
    }
    r.True("... smoke, within the radius, seen through", fine);
    // Loudest at the probe by the sound.
    int   nearest = NearestProbe(field.Field(), mouth), loudest = 0;
    for (size_t i = 0; i < probes.size(); ++i)
        if (cloud.Values()[i] > cloud.Values()[static_cast<size_t>(loudest)]) loudest = static_cast<int>(i);
    r.Info("... at the probe by it", cloud.Values()[static_cast<size_t>(nearest)], "dB");
    r.True("... the loudest there or within 3 m of it",
           glm::distance(probes[static_cast<size_t>(loudest)].pos, probes[static_cast<size_t>(nearest)].pos) <= 3.1f);
    // Moved: worked out again.
    const std::vector<float> before = cloud.Values();
    cloud.Update(field, sim, mouth + glm::vec3(8.0f, 0.0f, 0.0f), eye);
    int changed = 0;
    for (size_t i = 0; i < before.size(); ++i) changed += before[i] != cloud.Values()[i] ? 1 : 0;
    r.True("the sound moved 8 m: worked out again", changed > 50);
    cloud.settings.pinned = true, cloud.settings.pin = mouth;
    cloud.Update(field, sim, mouth + glm::vec3(30.0f, 0.0f, 0.0f), eye);
    r.True("pinned: the sound stays where it was pinned", glm::distance(cloud.GetStats().from, mouth) < 1e-4f);
    cloud.settings.pinned = false;

    // The probes' own values.
    struct Case {
        SoundCloud::Mode mode;
        const char*      name;
    };
    for (const Case c : {Case{SoundCloud::Mode::Reverb, "reverb"}, Case{SoundCloud::Mode::Decay, "decay"}, Case{SoundCloud::Mode::Closed, "closed"}}) {
        cloud.SetMode(c.mode);
        cloud.settings.band = 0;
        cloud.Update(field, sim, mouth, eye);
        bool same = true;
        for (size_t i = 0; i < probes.size() && same; ++i) {
            const ac::Probe& p    = probes[i];
            const float      want = c.mode == SoundCloud::Mode::Reverb ? 10.0f * std::log10(std::max(p.late[0], 1e-12f))
                                    : c.mode == SoundCloud::Mode::Decay ? p.t60[0]
                                                                        : 1.0f - p.open;
            same = std::abs(cloud.Values()[i] - want) < 1e-4f;
        }
        r.True((std::string(c.name) + ": each probe's own value (the low band)").c_str(), same);
    }

    // Off the path: a range over every value; a field not baked.
    cloud.SetMode(SoundCloud::Mode::Decay);
    cloud.settings.lo = 50.0f, cloud.settings.hi = 60.0f;
    cloud.Update(field, sim, mouth, eye);
    r.True("a range over every value: nothing drawn", cloud.GetStats().puffs == 0);
    SoundField none;
    cloud.SetMode(SoundCloud::Mode::Source);
    cloud.Update(none, sim, mouth, eye);
    r.True("no bake: nothing drawn", cloud.GetStats().puffs == 0);
    cloud.Update(field, sim, mouth, eye);
    r.True("... baked again: drawn again", cloud.GetStats().puffs > 0);
}

void AcousticsBakeEmpty(Simulation&, Report& r) {
    // Nothing at all: no probes; the open air everywhere; the straight way.
    Boxes            nothing;
    ac::BakeSettings s;
    s.min = glm::vec3(-5.0f), s.max = glm::vec3(5.0f);
    const ac::Field f = BakeTimed(nothing, s, "nothing");
    r.True("nothing to stand on: no probes", f.Empty() && f.Links().empty());
    const ac::Probe at = f.At({0, 1, 0}, nothing.Rays());
    r.True("... the open air there", at.open == 1.0f && at.late[1] == 0.0f);
    r.Near("... no reverb", ac::ReverbFor(at, {0, 0, -1}, {0, 1, 0}).gain, 0.0f, 0.0f);
    r.True("... the straight way", f.Way({0, 1, 0}, {3, 1, 0}, nothing.Rays()).found);
    // A probe cap: no more than asked.
    Boxes floor;
    floor.Add({-50.0f, -0.3f, -50.0f}, {50.0f, 0.0f, 50.0f}, "asphalt");
    ac::BakeSettings few;
    few.min = {-50.0f, -1.0f, -50.0f}, few.max = {50.0f, 3.0f, 50.0f}, few.maxProbes = 20, few.rays = 32;
    few.focus = {30.0f, 0.0f, -20.0f};
    const ac::Field capped = BakeTimed(floor, few, "capped");
    r.Near("capped at 20 probes", static_cast<float>(capped.Probes().size()), 20.0f, 0.0f);
    float farthest = 0.0f;
    for (const ac::Probe& p : capped.Probes()) farthest = std::max(farthest, glm::length(glm::vec2(p.pos.x - 30.0f, p.pos.z + 20.0f)));
    r.Info("... the farthest from the focus", farthest, "m");
    r.True("... those round the focus (within 9 m of it)", farthest < 9.0f);
}


bool InsideBox(const LevelBox& b, const glm::vec3& p) {
    const glm::vec3 local = glm::inverse(b.rot) * (p - b.center);
    return std::abs(local.x) < b.half.x && std::abs(local.y) < b.half.y && std::abs(local.z) < b.half.z;
}

void AcousticsLevel(Simulation& sim, Report& r) {
    // The test level, baked with the game's own rays and settings (world/SoundField), then read
    // back from the cache.
    SoundField             field;
    const ac::BakeSettings s = SoundField::SettingsFor(sim);
    r.True("the level has a box to bake in", s.max.x > s.min.x && s.max.z > s.min.z);
    std::printf("##   box %.0f %.0f %.0f .. %.0f %.0f %.0f\n", s.min.x, s.min.y, s.min.z, s.max.x, s.max.y, s.max.z);
    std::string report;
    auto        t0    = std::chrono::steady_clock::now();
    const bool  baked = field.Build(sim, s, false, &report);
    const float bakeS = std::chrono::duration<float>(std::chrono::steady_clock::now() - t0).count();
    std::printf("##   %s\n", report.c_str());
    r.True("baked", baked && field.Ready());
    r.Info("bake", bakeS, "s");
    r.True("... in under 60 s", bakeS < 60.0f);
    const auto& probes = field.Field().Probes();
    r.Info("probes", static_cast<float>(probes.size()));
    r.True("a probe every 3 m of the main floor at least (300)", probes.size() >= 300);

    // Each probe 1.6 m over a floor, none inside a solid box, every number finite.
    const auto   ray   = SoundField::Rays(sim);
    const Level& L     = sim.GetLevel();
    int          floating = 0, buried = 0, odd = 0, open = 0, materials[64] = {};
    for (const ac::Probe& p : probes) {
        ac::Hit hit;
        if (!ray(p.pos, {0.0f, -1.0f, 0.0f}, 3.0f, -1, hit) || std::abs(hit.distance - s.height) > 0.05f) ++floating;
        else {
            ++materials[std::clamp(hit.material, 0, 63)];
            if (hit.material == 0 && materials[0] <= 3) std::printf("##   generic floor under %.2f %.2f %.2f (body %d)\n", p.pos.x, p.pos.y, p.pos.z, hit.body);
        }
        for (const LevelBox& b : L.boxes)
            if (b.collide && !b.walkway && b.porosity <= 0.0f && InsideBox(b, p.pos)) {
                if (++buried <= 5)
                    std::printf("##   buried at %.2f %.2f %.2f in box %.2f %.2f %.2f half %.2f %.2f %.2f\n", p.pos.x, p.pos.y, p.pos.z, b.center.x, b.center.y, b.center.z,
                                b.half.x, b.half.y, b.half.z);
                break;
            }
        for (int k = 0; k < 3; ++k)
            if (!std::isfinite(p.t60[k]) || p.t60[k] < 0.0f || p.t60[k] > 20.0f || !std::isfinite(p.late[k]) || p.late[k] < 0.0f) ++odd;
        if (p.open > 0.5f) ++open;
    }
    r.Near("probes not 1.6 m over a floor", static_cast<float>(floating), 0.0f, 0.0f);
    r.Near("probes inside a solid box", static_cast<float>(buried), 0.0f, 0.0f);
    r.Near("probes with an odd T60 or level", static_cast<float>(odd), 0.0f, 0.0f);
    r.Info("share under the open sky", static_cast<float>(open) / static_cast<float>(std::max<size_t>(probes.size(), 1)));
    r.True("most of the test level is open air", open * 2 > static_cast<int>(probes.size()));
    int kinds = 0;
    for (int m = 0; m < 64; ++m)
        if (materials[m] > 0) {
            ++kinds;
            std::printf("##   floor %-9s %d probes\n", ac::Materials()[static_cast<size_t>(m)].name.c_str(), materials[m]);
        }
    r.True("floors of more than one material", kinds >= 2);
    r.Near("no floor taken as generic", static_cast<float>(materials[0]), 0.0f, 0.0f);

    // A sound where one starts, heard over the level (what the sound cloud draws).
    t0                = std::chrono::steady_clock::now();
    const auto spread = field.Field().Spread(L.playerSpawn + glm::vec3(0.0f, 1.6f, 0.0f), ray);
    const float spreadMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    int         reached  = 0;
    for (const auto& a : spread) reached += a.reached ? 1 : 0;
    r.Info("spread from the start", spreadMs, "ms");
    r.Info("... probes reached round, 120 m", static_cast<float>(reached));
    r.True("... some reached", reached > 50);
    r.True("... in under 100 ms", spreadMs < 100.0f);

    // Read back: the same probes, much sooner.
    SoundField again;
    t0               = std::chrono::steady_clock::now();
    const bool read  = again.Build(sim, s, true, &report);
    const float readS = std::chrono::duration<float>(std::chrono::steady_clock::now() - t0).count();
    std::printf("##   %s\n", report.c_str());
    r.True("read from the cache", read && report.find("read from") != std::string::npos);
    r.Info("read", readS, "s");
    r.True("... in a tenth of the bake's time", readS < 0.1f * bakeS);
    bool same = again.Field().Probes().size() == probes.size() && again.Key() == field.Key();
    for (size_t i = 0; same && i < probes.size(); ++i) {
        const ac::Probe &a = probes[i], &b = again.Field().Probes()[i];
        same = a.pos == b.pos && a.t60[1] == b.t60[1] && a.late[1] == b.late[1] && a.open == b.open && a.links == b.links;
    }
    r.True("... the very same probes", same);
    r.True("... and links", again.Field().Links().size() == field.Field().Links().size());

    // Off the path.
    ac::BakeSettings finer = s;
    finer.spacing          = 2.5f;
    r.True("other settings: another key", SoundField::KeyOf(sim, finer) != field.Key());
    ac::BakeSettings threads = s;
    threads.threads          = 1;
    r.True("other thread count: the same key", SoundField::KeyOf(sim, threads) == field.Key());
    r.True("the same level twice: the same key", SoundField::KeyOf(sim, s) == field.Key());
    // A file under another key is not taken.
    const std::string path = SoundField::CachePath(field.Key()), wrong = SoundField::CachePath(field.Key() ^ 1ull);
    std::error_code   ec;
    std::filesystem::copy_file(path, wrong, std::filesystem::copy_options::overwrite_existing, ec);
    ac::Field other;
    r.True("a cache file renamed to another key: refused", !ec && !other.Load(wrong, field.Key() ^ 1ull) && other.Empty());
    std::filesystem::remove(wrong, ec);
    // A cut file (the game stopped while saving): baked again, not half read.
    const auto size = std::filesystem::file_size(path, ec);
    std::filesystem::resize_file(path, size / 2, ec);
    SoundField cut;
    r.True("a cut cache file: baked again", cut.Build(sim, s, true, &report) && report.find("read from") == std::string::npos);
    r.True("... the same probes", cut.Field().Probes().size() == probes.size());
    r.True("... and saved whole again", std::filesystem::file_size(path, ec) == size);
    // A missing file: baked again.
    std::filesystem::remove(path, ec);
    SoundField gone;
    r.True("no cache file: baked", gone.Build(sim, s, true, &report) && report.find("read from") == std::string::npos && gone.Ready());
    // Nothing to bake in.
    ac::BakeSettings none = s;
    none.max              = none.min;
    SoundField nothing;
    r.True("an empty box: nothing baked, said so", !nothing.Build(sim, none, true, &report) && !nothing.Ready() && report.find("nothing") != std::string::npos);
    gone.Clear();
    r.True("cleared: not ready", !gone.Ready() && gone.Key() == 0);
}

}  // namespace

std::vector<kit::Scenario> AcousticsScenarios() {
    return {
        {"acoustics_air", AcousticsAir},           {"acoustics_materials", AcousticsMaterials}, {"acoustics_diffraction", AcousticsDiffraction},
        {"sound_device_bands", SoundDeviceBands}, {"sound_device_eax", SoundDeviceEax},
        {"acoustics_bake_room", AcousticsBakeRoom},   {"acoustics_bake_carpet", AcousticsBakeCarpet}, {"acoustics_bake_open", AcousticsBakeOpen},
        {"acoustics_bake_rooms", AcousticsBakeRooms}, {"acoustics_bake_empty", AcousticsBakeEmpty},
        {"acoustics_level", AcousticsLevel},           {"acoustics_spread", AcousticsSpread}, {"acoustics_cloud", AcousticsCloud},
    };
}
