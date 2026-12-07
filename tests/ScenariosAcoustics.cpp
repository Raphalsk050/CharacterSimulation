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
void AcousticsBakeRooms(Simulation&, Report& r) {
    Boxes       w;
    const float t = 0.3f;
    w.Add({-t, -t, -t}, {12.3f + t, 0.0f, 6.0f + t}, "concrete");  // floor
    w.Add({-t, 3.0f, -t}, {12.3f + t, 3.0f + t, 6.0f + t}, "concrete");  // roof
    w.Add({-t, 0.0f, -t}, {0.0f, 3.0f, 6.0f + t}, "concrete");
    w.Add({12.3f, 0.0f, -t}, {12.3f + t, 3.0f, 6.0f + t}, "concrete");
    w.Add({0.0f, 0.0f, -t}, {12.3f, 3.0f, 0.0f}, "concrete");
    w.Add({0.0f, 0.0f, 6.0f}, {12.3f, 3.0f, 6.0f + t}, "concrete");
    // The wall between, x 6 to 6.3: a door from z 4 to 5, 2.2 m high.
    w.Add({6.0f, 0.0f, 0.0f}, {6.3f, 3.0f, 4.0f}, "concrete");
    w.Add({6.0f, 0.0f, 5.0f}, {6.3f, 3.0f, 6.0f}, "concrete");
    w.Add({6.0f, 2.2f, 4.0f}, {6.3f, 3.0f, 5.0f}, "concrete");
    ac::BakeSettings s;
    s.min = {-1.0f, -1.0f, -1.0f}, s.max = {13.5f, 5.0f, 7.5f}, s.spacing = 1.5f, s.rays = 256, s.bounces = 24;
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
    r.Near("capped at 20 probes", static_cast<float>(BakeTimed(floor, few, "capped").Probes().size()), 20.0f, 0.0f);
}

}  // namespace

std::vector<kit::Scenario> AcousticsScenarios() {
    return {
        {"acoustics_air", AcousticsAir},           {"acoustics_materials", AcousticsMaterials}, {"acoustics_diffraction", AcousticsDiffraction},
        {"sound_device_bands", SoundDeviceBands}, {"sound_device_eax", SoundDeviceEax},
        {"acoustics_bake_room", AcousticsBakeRoom},   {"acoustics_bake_carpet", AcousticsBakeCarpet}, {"acoustics_bake_open", AcousticsBakeOpen},
        {"acoustics_bake_rooms", AcousticsBakeRooms}, {"acoustics_bake_empty", AcousticsBakeEmpty},
    };
}
