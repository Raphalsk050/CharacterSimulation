// The loudspeaker itself (the engine's se::AudioSystem, and app/Audio.cpp on it), checked by ear
// without one: OpenAL mixes into memory (its loopback device) and the samples are measured. Which
// side a sound comes from and that turning round swaps it, what distance takes, the low-pass taking
// the treble and not the bass, a sound starting late by its delay, pitch and Doppler moving the
// frequency, which sound gives its voice up when all are busy; and the game's own sounds (a car to
// one side, a knock far off) arriving where, when and how they should. Nothing is heard.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include <engine/audio/Audio.h>
#include <engine/audio/AudioManager.h>
#include <engine/audio/AudioSystem.h>

#include "TestKit.h"
#include "app/Audio.h"
#include "world/Sound.h"

using namespace kit;
using namespace loco;

namespace {

constexpr int kRate = 48000;

// A loopback AudioSystem for the length of a test (HRTF off: plain panning, the same everywhere).
struct Device {
    bool ok = false;
    explicit Device(Report& r, int voices = 16) {
        se::AudioOptions o;
        o.voices       = voices;
        o.loopback     = true;
        o.loopbackRate = kRate;
        o.hrtf         = se::HrtfMode::Off;
        ok             = se::AudioSystem::Initialise(o);
        r.True("OpenAL mixes into memory (OpenAL32.dll beside loco_tests)", ok);
    }
    ~Device() { se::AudioSystem::Destroy(); }
    se::AudioSystem& operator*() const { return *se::AudioSystem::GetAudioSystem(); }
    se::AudioSystem* operator->() const { return se::AudioSystem::GetAudioSystem(); }
};

// Mono, one second, whole cycles: it loops without a join.
const se::AudioClip* Tone(const std::string& name, float hz, float amp = 0.5f) {
    se::PcmData pcm;
    pcm.channels = 1, pcm.sampleRate = kRate;
    pcm.samples.resize(kRate);
    for (int i = 0; i < kRate; ++i) pcm.samples[static_cast<size_t>(i)] = static_cast<int16_t>(std::lround(amp * 32767.0f * std::sin(kTwoPi * hz * static_cast<float>(i) / kRate)));
    return se::AudioManager::FromPcm(name, pcm);
}

// What came out: left and right, interleaved.
struct Heard2 {
    std::vector<float> lr;
    size_t             Frames() const { return lr.size() / 2; }
    float              Rms(int ch, size_t from = 0, size_t to = SIZE_MAX) const {
        to = std::min(to, Frames());
        double s = 0.0;
        for (size_t i = from; i < to; ++i) s += double(lr[i * 2 + ch]) * lr[i * 2 + ch];
        return to > from ? static_cast<float>(std::sqrt(s / double(to - from))) : 0.0f;
    }
    // Upward zero crossings a second, on both channels added.
    float Hz(size_t from, size_t to) const {
        to        = std::min(to, Frames());
        int   n   = 0;
        float was = lr[from * 2] + lr[from * 2 + 1];
        size_t first = 0, last = 0;
        for (size_t i = from + 1; i < to; ++i) {
            const float v = lr[i * 2] + lr[i * 2 + 1];
            if (was < 0.0f && v >= 0.0f) {
                if (n == 0) first = i;
                last = i, ++n;
            }
            was = v;
        }
        return n > 1 ? static_cast<float>(n - 1) * kRate / static_cast<float>(last - first) : 0.0f;
    }
    // When it first makes any sound, in seconds.
    float Onset(float floor = 1e-3f) const {
        for (size_t i = 0; i < Frames(); ++i)
            if (std::abs(lr[i * 2]) > floor || std::abs(lr[i * 2 + 1]) > floor) return static_cast<float>(i) / kRate;
        return -1.0f;
    }
};

// Mixes `seconds`, ten milliseconds at a time, with the system's Update after each (as a game frame:
// told the time that has gone by).
Heard2 Mix(se::AudioSystem& a, float seconds, const std::function<void(float)>& frame = nullptr) {
    Heard2    out;
    const int block = kRate / 100;
    for (int k = 0; k * 0.01f < seconds - 1e-4f; ++k) {
        if (frame) frame(k * 0.01f);
        const size_t at = out.lr.size();
        out.lr.resize(at + static_cast<size_t>(block) * 2);
        a.Render(out.lr.data() + at, block);
        a.Update(0.01f);
    }
    return out;
}

void SoundDeviceOpen(Simulation&, Report& r) {
    Device d(r, 12);
    if (!d.ok) return;
    r.True("a low-pass on every voice (EFX)", d->LowpassAvailable());
    r.Near("voices", static_cast<float>(d->Stats().voices), 12.0f, 0.0f);
    r.Near("mixing rate", static_cast<float>(d->SampleRate()), static_cast<float>(kRate), 0.0f, "Hz");
    r.True("HRTF off when asked off", !d->HrtfActive());
    // Nothing playing: silence.
    const Heard2 quiet = Mix(*d, 0.1f);
    r.Max("nothing playing: what comes out", quiet.Rms(0) + quiet.Rms(1), 1e-6f);
    // A stereo .wav read, mixed down, put in a buffer.
    const auto  path = std::filesystem::temp_directory_path() / "loco_sound_device.wav";
    {
        std::vector<uint8_t> w;
        auto put = [&](uint32_t v, int n) { for (int k = 0; k < n; ++k) w.push_back(static_cast<uint8_t>(v >> (8 * k))); };
        const int frames = 4800;
        w.insert(w.end(), {'R', 'I', 'F', 'F'}), put(36 + frames * 4, 4), w.insert(w.end(), {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '});
        put(16, 4), put(1, 2), put(2, 2), put(kRate, 4), put(kRate * 4, 4), put(4, 2), put(16, 2);
        w.insert(w.end(), {'d', 'a', 't', 'a'}), put(frames * 4, 4);
        for (int i = 0; i < frames; ++i) put(static_cast<uint16_t>(8000), 2), put(static_cast<uint16_t>(static_cast<int16_t>(-4000)), 2);
        FILE* f = std::fopen(path.string().c_str(), "wb");
        if (f) std::fwrite(w.data(), 1, w.size(), f), std::fclose(f);
    }
    const se::AudioClip* clip = se::AudioManager::Load(path.string(), true);
    r.True("a 16-bit stereo .wav read", clip != nullptr);
    if (clip) {
        r.Near("... mixed to one channel", static_cast<float>(clip->Channels()), 1.0f, 0.0f);
        r.Near("... its length", clip->Length(), 0.1f, 1e-4f, "s");
    }
    se::PcmData pcm;
    std::string why;
    r.True("not a .wav: refused, and why", !se::DecodeWav(reinterpret_cast<const uint8_t*>("RIFFxxxxWAVX"), 12, pcm, &why) && !why.empty());
    std::error_code ec;
    std::filesystem::remove(path, ec);
}

// Which side: a tone to the right is louder in the right ear, to the left in the left; turned round,
// the same tone is on the other side; straight ahead, both alike.
void SoundDevicePan(Simulation&, Report& r) {
    Device d(r);
    if (!d.ok) return;
    const auto* tone = Tone("t/pan", 500.0f);
    auto side = [&](const glm::vec3& at, const glm::vec3& facing) {
        d->SetListener(glm::vec3(0.0f), facing);
        se::SoundDesc s;
        s.clip = tone, s.position = at, s.loop = true;
        const se::SoundId id = d->Play(s);
        const Heard2      h  = Mix(*d, 0.2f);
        d->Stop(id);
        return h.Rms(1, kRate / 20) / std::max(h.Rms(0, kRate / 20), 1e-6f);  // right over left
    };
    const glm::vec3 north(0.0f, 0.0f, -1.0f), south(0.0f, 0.0f, 1.0f);
    const float right = side({3.0f, 0.0f, 0.0f}, north), left = side({-3.0f, 0.0f, 0.0f}, north);
    const float ahead = side({0.0f, 0.0f, -3.0f}, north), turned = side({3.0f, 0.0f, 0.0f}, south);
    r.Min("a tone to the right: right ear over left", right, 2.0f);
    r.Max("a tone to the left: right ear over left", left, 0.5f);
    r.Near("straight ahead: both ears alike", ahead, 1.0f, 0.1f);
    r.Max("the same tone with the listener turned round: now on the left", turned, 0.5f);
}

// Distance: OpenAL's own law (inverse, clamped) when asked for, and none when the game has already
// said how loud it arrives.
void SoundDeviceDistance(Simulation&, Report& r) {
    Device d(r);
    if (!d.ok) return;
    const auto* tone = Tone("t/dist", 400.0f);
    d->SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    auto level = [&](float metres, bool attenuate) {
        se::SoundDesc s;
        s.clip = tone, s.position = {0.0f, 0.0f, -metres}, s.loop = true, s.attenuate = attenuate;
        s.referenceDistance = 1.0f, s.maxDistance = 100.0f;
        const se::SoundId id = d->Play(s);
        const Heard2      h  = Mix(*d, 0.15f);
        d->Stop(id);
        return h.Rms(0, kRate / 20) + h.Rms(1, kRate / 20);
    };
    const float near1 = level(1.0f, true), far8 = level(8.0f, true), far8flat = level(8.0f, false);
    r.Near("eight times as far: an eighth as loud", far8 / near1, 0.125f, 0.01f);
    r.Near("not attenuated: as loud at 8 m as at 1 m", far8flat / near1, 1.0f, 0.02f);
}

// The low-pass takes the treble and leaves the bass.
void SoundDeviceLowpass(Simulation&, Report& r) {
    Device d(r);
    if (!d.ok) return;
    d->SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    auto through = [&](const se::AudioClip* clip, float lowpass) {
        se::SoundDesc s;
        s.clip = clip, s.position = {0.0f, 0.0f, -1.0f}, s.loop = true;
        const se::SoundId open = d->Play(s);
        const float       full = [&] { const Heard2 h = Mix(*d, 0.15f); return h.Rms(0, kRate / 20) + h.Rms(1, kRate / 20); }();
        d->SetLowpass(open, lowpass);
        const Heard2 h = Mix(*d, 0.15f);
        d->Stop(open);
        return (h.Rms(0, kRate / 20) + h.Rms(1, kRate / 20)) / std::max(full, 1e-6f);
    };
    const float treble = through(Tone("t/hi", 12000.0f), 0.1f), bass = through(Tone("t/lo", 150.0f), 0.1f);
    r.Max("low-pass 0.1: a 12 kHz tone keeps", treble, 0.2f);
    r.Near("... a 150 Hz tone keeps", bass, 1.0f, 0.1f);
    r.Near("the game's air: nothing lost near", AirLowpass(0.0f), 1.0f, 0.0f);
    r.Max("... at 700 Hz (a few hundred metres)", AirLowpass(700.0f), 0.2f);
    r.True("... less treble the lower the cutoff", AirLowpass(2000.0f) < AirLowpass(8000.0f) && AirLowpass(8000.0f) < AirLowpass(20000.0f));
}

// Late by its delay; higher by its pitch; and by its speed towards the listener (Doppler).
void SoundDeviceTime(Simulation&, Report& r) {
    Device d(r);
    if (!d.ok) return;
    d->SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    const auto*   tone = Tone("t/time", 500.0f);
    se::SoundDesc s;
    s.clip = tone, s.position = {0.0f, 0.0f, -2.0f}, s.delay = 0.25f;
    const se::SoundId late = d->Play(s);
    r.True("a sound in its delay counts as playing", d->IsPlaying(late));
    const Heard2 h = Mix(*d, 0.4f);
    r.Near("delay 0.25 s: first heard at", h.Onset(), 0.25f, 0.006f, "s");
    d->Stop(late);
    Mix(*d, 0.05f);
    s.delay = 0.0f, s.loop = true, s.pitch = 2.0f;
    se::SoundId  up    = d->Play(s);
    const Heard2 twice = Mix(*d, 0.3f);
    d->Stop(up);
    r.Near("pitch 2: a 500 Hz tone heard at", twice.Hz(kRate / 20, SIZE_MAX), 1000.0f, 10.0f, "Hz");
    // Coming straight at the listener at 30 m/s: 343.3 / (343.3 - 30) higher.
    s.pitch = 1.0f, s.position = {0.0f, 0.0f, -40.0f}, s.velocity = {0.0f, 0.0f, 30.0f}, s.attenuate = false;
    up                 = d->Play(s);
    const Heard2 come  = Mix(*d, 0.3f);
    d->Stop(up);
    r.Near("coming at 30 m/s: 500 Hz heard at", come.Hz(kRate / 20, SIZE_MAX), 500.0f * 343.3f / (343.3f - 30.0f), 6.0f, "Hz");
}

// All voices busy: a quieter sound is not played, a louder one takes the quietest's voice, and a
// more important one takes a voice whatever its level.
void SoundDeviceVoices(Simulation&, Report& r) {
    Device d(r, 4);
    if (!d.ok) return;
    d->SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    const auto*              tone = Tone("t/voices", 300.0f);
    std::vector<se::SoundId> ids;
    for (int k = 0; k < 4; ++k) {
        se::SoundDesc s;
        s.clip = tone, s.loop = true, s.attenuate = false, s.volume = 0.5f + 0.1f * static_cast<float>(k);
        ids.push_back(d->Play(s));
    }
    Mix(*d, 0.02f);
    r.Near("four voices, four sounds", static_cast<float>(d->Stats().playing), 4.0f, 0.0f);
    se::SoundDesc quiet;
    quiet.clip = tone, quiet.attenuate = false, quiet.volume = 0.1f;
    r.True("a quieter one: not played", d->Play(quiet) == 0 && d->Stats().dropped == 1);
    se::SoundDesc loud = quiet;
    loud.volume        = 0.9f;
    const se::SoundId l = d->Play(loud);
    r.True("a louder one: takes a voice", l != 0 && d->IsPlaying(l));
    r.True("... the quietest's", !d->IsPlaying(ids[0]) && d->IsPlaying(ids[1]));
    se::SoundDesc must = quiet;
    must.priority      = 5;
    const se::SoundId m = d->Play(must);
    r.True("a more important one, quiet: takes a voice", m != 0 && d->IsPlaying(m) && d->Stats().stolen == 2);
    // A clip freed while it plays: its sounds stop first (its buffer would not go otherwise).
    se::AudioManager::Unload("t/voices");
    r.Near("its clip unloaded: its sounds stopped", static_cast<float>(d->Stats().playing), 0.0f, 0.0f);
}

// The game's loudspeaker on the device: a car to the right is heard on the right and keeps its
// voices through a burst of shots; a knock 68.6 m to the left arrives 0.2 s late, on the left,
// dulled.
void SoundDeviceGame(Simulation&, Report& r) {
    Device d(r, 64);
    if (!d.ok) return;
    const size_t before = se::AudioManager::Count();
    Audio        audio;
    const auto   none = std::filesystem::temp_directory_path() / "loco_no_sounds";
    r.True("the loudspeaker starts on the device it is given", audio.Init(none.string()) && audio.Ready());
    audio.SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    std::vector<EngineSound> cars(1);
    cars[0].car = 7, cars[0].pos = {6.0f, 0.0f, 0.0f}, cars[0].rpm = 2500.0f, cars[0].throttle = 0.6f, cars[0].on = true;
    audio.Engines(cars);
    Heard2 h = Mix(*d, 0.2f, [&](float) { audio.Engines(cars); });
    r.Min("a car running 6 m to the right: right ear over left", h.Rms(1, kRate / 20) / std::max(h.Rms(0, kRate / 20), 1e-6f), 2.0f);
    // Shots everywhere: more than there are voices.
    std::vector<Sound> burst;
    for (int k = 0; k < 80; ++k) {
        Sound s;
        s.cue = Cue::CarCrash, s.pos = {std::sin(0.3f * k) * 4.0f, 0.0f, std::cos(0.3f * k) * 4.0f};
        burst.push_back(s);
    }
    audio.Play(burst);
    h = Mix(*d, 0.1f, [&](float) { audio.Engines(cars); });
    r.Min("eighty knocks at once: voices sounding", static_cast<float>(audio.Playing()), 60.0f);
    audio.Engines({});
    Mix(*d, 1.0f);
    r.Near("the car gone and the knocks over: nothing sounding", static_cast<float>(audio.Playing()), 0.0f, 0.0f);
    Sound distant;
    distant.cue = Cue::CarCrash, distant.pos = {-68.6f, 0.0f, 0.0f}, distant.gain = 1.3f;
    audio.Play({distant});
    h = Mix(*d, 0.5f);
    r.Near("a knock 68.6 m away: first heard at", h.Onset(1e-4f), 0.2f, 0.011f, "s");  // (68.6 / 343 = 0.2: on a block edge)
    const size_t from = static_cast<size_t>(0.2f * kRate);
    r.Max("... on the left: right ear over left", h.Rms(1, from) / std::max(h.Rms(0, from), 1e-9f), 0.5f);
    audio.Shutdown();
    r.True("shut down: the device it was given is still there", se::AudioSystem::GetAudioSystem() != nullptr);
    r.Near("... and the clips it made are gone", static_cast<float>(se::AudioManager::Count()), static_cast<float>(before), 0.0f);
}

// The room the listener is in (SetReverb): a click rings on after it stops, longer the longer the
// room's decay; with the room's level at nought, or a voice that sends nothing to it, it does not.
void SoundDeviceReverb(Simulation&, Report& r) {
    Device d(r);
    if (!d.ok) return;
    r.True("a reverberation unit (EFX)", d->ReverbAvailable());
    d->SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    se::PcmData pcm;
    pcm.channels = 1, pcm.sampleRate = kRate;
    pcm.samples.resize(kRate / 50);  // 20 ms of 1 kHz
    for (size_t i = 0; i < pcm.samples.size(); ++i)
        pcm.samples[i] = static_cast<int16_t>(std::lround(0.6f * 32767.0f * std::sin(kTwoPi * 1000.0f * static_cast<float>(i) / kRate)));
    const se::AudioClip* click = se::AudioManager::FromPcm("t/click", pcm);
    // What is heard from `from` to `to` seconds after the click starts.
    auto after = [&](float gain, float decay, float send, float from, float to) {
        se::ReverbDesc room;
        room.gain = gain, room.decayTime = decay;
        d->SetReverb(room, true);
        Mix(*d, 0.05f);
        se::SoundDesc s;
        s.clip = click, s.position = {0.0f, 0.0f, -2.0f}, s.attenuate = false, s.reverbSend = send;
        d->Play(s);
        const Heard2 h = Mix(*d, 1.2f);
        Mix(*d, 2.5f);  // (the room dies away before the next)
        const size_t a = static_cast<size_t>(from * kRate), b = static_cast<size_t>(to * kRate);
        return h.Rms(0, a, b) + h.Rms(1, a, b);
    };
    const float dry = after(0.0f, 1.0f, 1.0f, 0.1f, 0.4f), wet = after(0.5f, 1.0f, 1.0f, 0.1f, 0.4f), unsent = after(0.5f, 1.0f, 0.0f, 0.1f, 0.4f);
    std::printf("##   after the click (0.1 to 0.4 s): dry %.6f, in a room %.6f, not sent %.6f\n", dry, wet, unsent);
    r.Max("no room: nothing after the click", dry, 1e-4f);
    r.Min("a room (decay 1 s): it rings on after the click", wet, 5e-3f);
    r.Max("... a voice that sends nothing to it: nothing", unsent, 1e-4f);
    const float shortRoom = after(0.5f, 0.3f, 1.0f, 0.5f, 0.9f), longRoom = after(0.5f, 2.0f, 1.0f, 0.5f, 0.9f);
    std::printf("##   0.5 to 0.9 s on: decay 0.3 s %.6f, decay 2 s %.6f\n", shortRoom, longRoom);
    r.Min("decay 2 s against 0.3 s: more left half a second on", longRoom / std::max(shortRoom, 1e-7f), 5.0f);
    se::ReverbDesc none;
    none.gain = 0.0f;
    d->SetReverb(none, true);
}

// A step's end, through the reverberation the game gives the space round the listener (ReverbFor of
// SoundDirector::Space): it dies away as a hiss, never ringing on as a note. (2026-12-07, the
// user: a buzz at the end of every step.) A short burst of noise stands for the step; the tail
// after it is looked at for narrow peaks in its spectrum (a ringing: few echoes, evenly apart) and
// for how loud it is against the burst.
void SoundDeviceTail(Simulation& sim, Report& r) {
    struct Place {
        std::string name;
        Acoustics   room;
    };
    std::vector<Place> places;
    auto behind = [](Simulation& s) {  // (where the game's camera is: behind the head and over it)
        const Character& p = s.Player();
        return p.HeadWorld() + kUp * 0.6f - p.Forward() * 3.5f;
    };
    sim.Reset();
    Run(sim, 0.3f, nullptr);
    places.push_back({"test level, the spawn", SoundDirector::Space(sim, behind(sim))});
    if (sim.TeleportPlayerTo("apartment")) Run(sim, 0.3f, nullptr), places.push_back({"the apartment", SoundDirector::Space(sim, sim.Player().HeadWorld())});
    if (sim.TeleportPlayerTo("track")) Run(sim, 0.3f, nullptr), places.push_back({"the track", SoundDirector::Space(sim, behind(sim))});
    {
        auto        flat = std::make_unique<Simulation>();
        SimOptions  opt;
        std::string err;
        opt.flatLevel = true, opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
        if (flat->Init(opt, &err)) Run(*flat, 0.3f, nullptr), places.push_back({"a flat plane", SoundDirector::Space(*flat, behind(*flat))});
        auto demo = std::make_unique<Simulation>();
        opt           = SimOptions{};
        opt.level     = "scene:maps/terrain_demo/scene.json";
        opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
        if (demo->Init(opt, &err)) {
            Run(*demo, 0.3f, nullptr);
            places.push_back({"terrain demo, the camera", SoundDirector::Space(*demo, behind(*demo))});
            places.push_back({"terrain demo, the head", SoundDirector::Space(*demo, demo->Player().HeadWorld())});
        }
    }
    r.Min("places measured", static_cast<float>(places.size()), 5.0f);

    Device d(r);
    if (!d.ok) return;
    d->SetListener(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    se::PcmData pcm;
    pcm.channels = 1, pcm.sampleRate = kRate;
    pcm.samples.resize(kRate / 100);  // 10 ms of noise, dying away
    uint32_t seed = 7u;
    for (size_t i = 0; i < pcm.samples.size(); ++i) {
        seed           = seed * 1664525u + 1013904223u;
        const float n  = static_cast<float>(seed >> 8) / 8388608.0f - 1.0f;
        pcm.samples[i] = static_cast<int16_t>(std::lround(0.7f * 32767.0f * n * std::exp(-static_cast<float>(i) / (kRate * 0.003f))));
    }
    const se::AudioClip* burst = se::AudioManager::FromPcm("t/burst", pcm);
    // The tail's spectrum, 100 Hz to 5 kHz (Welch, 4096-sample Hann windows, half over each other):
    // the highest bin against the median of the bins round it (a quarter of an octave either side).
    auto peakiness = [](const std::vector<float>& x) {
        const int          n = 4096, lo = 100 * n / kRate, hi = 5000 * n / kRate;
        std::vector<double> power(static_cast<size_t>(hi + 1), 0.0);
        int                 segments = 0;
        for (size_t from = 0; from + n <= x.size(); from += n / 2, ++segments) {
            for (int k = lo; k <= hi; ++k) {
                double re = 0.0, im = 0.0;
                for (int i = 0; i < n; ++i) {
                    const double w = 0.5 - 0.5 * std::cos(2.0 * 3.14159265358979 * i / (n - 1));
                    const double a = 2.0 * 3.14159265358979 * k * i / n;
                    re += w * x[from + static_cast<size_t>(i)] * std::cos(a), im -= w * x[from + static_cast<size_t>(i)] * std::sin(a);
                }
                power[static_cast<size_t>(k)] += re * re + im * im;
            }
        }
        float worst = 0.0f, at = 0.0f;
        for (int k = lo; k <= hi; ++k) {
            const int           span = std::max(3, k / 6);
            std::vector<double> round;
            for (int j = std::max(lo, k - span); j <= std::min(hi, k + span); ++j)
                if (j != k) round.push_back(power[static_cast<size_t>(j)]);
            std::nth_element(round.begin(), round.begin() + static_cast<long>(round.size() / 2), round.end());
            const float db = 10.0f * std::log10(static_cast<float>(power[static_cast<size_t>(k)] / std::max(round[round.size() / 2], 1e-30)));
            if (db > worst) worst = db, at = static_cast<float>(k) * kRate / n;
        }
        return std::pair<float, float>{segments ? worst : 0.0f, at};
    };
    for (const Place& pl : places) {
        const Acoustics& a = pl.room;
        d->SetReverb(ReverbFor(a), true);
        Mix(*d, 0.05f);
        se::SoundDesc s;
        s.clip = burst, s.position = {0.0f, -1.5f, -2.0f}, s.attenuate = false, s.reverbSend = 1.0f;
        d->Play(s);
        const Heard2 h = Mix(*d, 0.9f);
        Mix(*d, 2.0f);  // (the room dies away before the next)
        const float  on   = std::max(h.Onset(), 0.0f);
        const size_t from = static_cast<size_t>((on + 0.04f) * kRate), to = std::min(h.Frames(), static_cast<size_t>((on + 0.6f) * kRate));
        std::vector<float> tail;
        for (size_t i = from; i < to; ++i) tail.push_back(h.lr[i * 2] + h.lr[i * 2 + 1]);
        const float direct = h.Rms(0, static_cast<size_t>(on * kRate), static_cast<size_t>((on + 0.012f) * kRate)) + h.Rms(1, static_cast<size_t>(on * kRate), static_cast<size_t>((on + 0.012f) * kRate));
        const float after  = h.Rms(0, from, to) + h.Rms(1, from, to);
        const auto  peak   = after > 1e-5f ? peakiness(tail) : std::pair<float, float>{0.0f, 0.0f};
        const se::ReverbDesc v = ReverbFor(a);
        std::printf("##   %-26s closed %.2f open %.2f size %5.1f m decay %.2f s wet %.3f early %.1f ms | density %.2f refl %.2f late %.1f ms | tail %6.1f dB, peak %4.1f dB at %4.0f Hz\n",
                    pl.name.c_str(), a.closed, a.open, a.size, a.decay, a.wet, a.early * 1000.0f, v.density, v.reflectionsGain, v.lateDelay * 1000.0f,
                    20.0f * std::log10(std::max(after, 1e-9f) / std::max(direct, 1e-9f)), peak.first, peak.second);
        r.Max((pl.name + ": the step's end does not ring as a note (narrowest peak over its neighbours)").c_str(), peak.first, 12.0f, "dB");
    }
    se::ReverbDesc none;
    none.gain = 0.0f;
    d->SetReverb(none, true);
}

// A set of footsteps made alike (LookAtStep, OddOnesOut), on made-up recordings: ten steps of
// noise at levels 20 dB apart and two low plops (a puddle among mud steps, 2026-12-07); a step with a
// quiet lead-in before it lands; one with a long hiss after it.
void SoundDeviceSteps(Simulation&, Report& r) {
    const int rate = 24000;
    uint32_t  seed = 99u;
    auto      noise = [&] {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<float>(seed >> 8) / 8388608.0f - 1.0f;
    };
    // (seconds of silence, then the step: noise or a 300 Hz plop, dying away over `decay` s; then
    // `hiss` s of noise at -25 dB)
    auto make = [&](float lead, bool plop, float level, float decay, float hiss) {
        std::vector<int16_t> x(static_cast<size_t>((lead + 0.3f + hiss) * rate));
        float                lp = 0.0f;
        for (size_t i = 0; i < x.size(); ++i) {
            const float t = static_cast<float>(i) / rate - lead;
            float       v = 0.0f;
            if (t < 0.0f) v = 0.018f * noise();  // (-35 dB: a shuffle before the foot lands)
            else if (t < 0.3f) {
                lp += 0.35f * (noise() - lp);  // (a little body under the noise)
                v = plop ? std::sin(6.2831853f * 300.0f * t) : 0.6f * noise() + 0.8f * lp;
                v *= std::exp(-t / decay);
            } else
                v = 0.056f * noise();
            x[i] = static_cast<int16_t>(std::lround(std::clamp(v * level, -1.0f, 1.0f) * 32767.0f));
        }
        return x;
    };
    std::vector<StepLook> set;
    for (int k = 0; k < 10; ++k) {
        const auto x = make(0.0f, false, std::pow(10.0f, -0.1f * static_cast<float>(k)), 0.05f + 0.004f * static_cast<float>(k), 0.0f);
        set.push_back(LookAtStep(x.data(), x.size(), rate));
    }
    for (int k = 0; k < 2; ++k) {
        const auto x = make(0.0f, true, 0.7f, 0.06f, 0.0f);
        set.push_back(LookAtStep(x.data(), x.size(), rate));
    }
    float lo = 1e9f, hi = -1e9f;
    for (int k = 0; k < 10; ++k) lo = std::min(lo, set[static_cast<size_t>(k)].level), hi = std::max(hi, set[static_cast<size_t>(k)].level);
    r.Near("ten steps 2 dB apart each: their levels measured that far apart", hi - lo, 18.0f, 1.5f, "dB");
    r.Min("a plop: low (its share under 400 Hz)", set[10].low, 0.5f);
    r.Max("... a step of noise: not", set[0].low, 0.3f);
    r.Max("... a plop is a tone (flatness)", set[10].flatness, 0.1f);
    const std::vector<bool> odd = OddOnesOut(set);
    int                     steps = 0;
    for (int k = 0; k < 10; ++k) steps += odd[static_cast<size_t>(k)] ? 0 : 1;
    r.Near("the ten steps kept (loud or quiet alike)", static_cast<float>(steps), 10.0f, 0.0f);
    r.True("the two plops left out", odd[10] && odd[11]);
    r.True("fewer than four: none left out", OddOnesOut({set[0], set[10], set[11]}) == std::vector<bool>(3, false));
    std::vector<StepLook> mixed;  // (two kinds half and half: no more than half go)
    for (int k = 0; k < 6; ++k) mixed.push_back(set[static_cast<size_t>(k % 2 ? 10 : k)]);
    int gone = 0;
    for (bool o : OddOnesOut(mixed)) gone += o ? 1 : 0;
    r.Max("half one kind, half another: no more than half left out", static_cast<float>(gone), 3.0f);
    // The lead-in and the tail.
    const auto  late = make(0.2f, false, 0.7f, 0.05f, 0.0f);
    const StepLook l = LookAtStep(late.data(), late.size(), rate);
    r.Near("a quiet lead-in of 0.2 s: played from just before the step", static_cast<float>(l.start) / rate, 0.19f, 0.012f, "s");
    const auto  hissing = make(0.0f, false, 0.7f, 0.05f, 0.6f);
    const StepLook h = LookAtStep(hissing.data(), hissing.size(), rate);
    r.Max("a hiss 25 dB under the step for 0.6 s after it: cut where the step has died", static_cast<float>(h.end) / rate, 0.3f, "s");
    r.Min("... not before the step itself has", static_cast<float>(h.end) / rate, 0.1f, "s");
    const auto  ringing = make(0.0f, false, 0.7f, 0.25f, 0.3f);  // (mud: still 8 dB under its peak 0.22 s on)
    const StepLook g = LookAtStep(ringing.data(), ringing.size(), rate);
    r.Near("a step that rings on: cut 0.22 s past its peak, under the next step", static_cast<float>(g.end) / rate, 0.22f, 0.02f, "s");
    r.True("nothing at all: nothing measured", LookAtStep(late.data(), 10, rate).end == 0);

    // HighPass (the cloth pack's rumble, 2026-12-07): a 50 Hz hum and a 1 kHz tone, one second each.
    auto tone = [&](float hz) {
        std::vector<int16_t> x(static_cast<size_t>(rate));
        for (size_t i = 0; i < x.size(); ++i) x[i] = static_cast<int16_t>(std::lround(16000.0f * std::sin(6.2831853f * hz * static_cast<float>(i) / rate)));
        return x;
    };
    auto level = [](const std::vector<int16_t>& x) {  // dB of its second half (the filter settled)
        double s = 0.0;
        for (size_t i = x.size() / 2; i < x.size(); ++i) s += double(x[i]) * x[i];
        return static_cast<float>(10.0 * std::log10(s / double(std::max<size_t>(x.size() / 2, 1)) + 1e-12));
    };
    for (const auto& [hz, want, tol, what] : {std::tuple{50.0f, -38.2f, 1.0f, "a 50 Hz hum under a 150 Hz high-pass: 38 dB down (24 an octave, 1.58 octaves)"},
                                             std::tuple{300.0f, 0.0f, 0.5f, "a 300 Hz tone (an octave over): kept"},
                                             std::tuple{1000.0f, 0.0f, 0.2f, "a 1 kHz tone: kept"}}) {
        auto       x  = tone(hz);
        const auto in = level(x);
        HighPass(x, rate, 150.0f);
        r.Near(what, level(x) - in, want, tol, "dB");
    }
    auto       hum = tone(50.0f);
    const auto was = hum;
    HighPass(hum, rate, 0.0f);
    r.True("high-pass at 0 Hz: nothing done", hum == was);
    HighPass(hum, rate, 0.6f * rate);
    r.True("high-pass over what the rate holds: nothing done", hum == was);
    std::vector<int16_t> none;
    HighPass(none, rate, 150.0f);
    r.True("high-pass on nothing: nothing", none.empty());
    std::vector<int16_t> loud(static_cast<size_t>(rate / 10), 32767);  // (a step to full scale: no wrap round)
    HighPass(loud, rate, 150.0f);
    r.Min("a full-scale step through it: its start still at the top (clamped, not wrapped round)", static_cast<float>(loud[0]), 30000.0f);
    r.Max("... and it settles to nothing (a high-pass passes no constant)", std::abs(static_cast<float>(loud.back())), 200.0f);
}

// Walking the terrain demo's path, as the game hears it: the director's sounds through the game's
// loudspeaker (app/Audio.cpp, the recordings in assets/sounds) into memory. Four mixes: as played,
// without the cloth that goes with each step, on the concrete set, the cloth alone. Each step is
// over 0.2 s on (between steps, quiet). LOCO_SOUND_WAV=<folder>: the mixes written there as .wav
// to be listened to.
void SoundDeviceWalk(Simulation&, Report& r) {
    const std::filesystem::path sounds = std::filesystem::path(LOCO_ASSETS_DIR) / "sounds";
    std::error_code             ec;
    if (!std::filesystem::exists(sounds / "passos", ec)) {
        r.Info("recordings: none installed (scripts\\sounds.ps1)", 0.0f);
        return;
    }
    Device d(r, 64);
    if (!d.ok) return;
    Audio audio;
    r.True("the loudspeaker starts with the recordings", audio.Init(sounds.string()) && audio.Ready());
    const char* wavDir = std::getenv("LOCO_SOUND_WAV");
    auto        write  = [&](const std::string& name, const std::vector<float>& lr) {
        if (!wavDir || !*wavDir) return;
        std::vector<uint8_t> w;
        auto put = [&](uint32_t v, int n) { for (int k = 0; k < n; ++k) w.push_back(static_cast<uint8_t>(v >> (8 * k))); };
        const uint32_t bytes = static_cast<uint32_t>(lr.size() * 2);
        w.insert(w.end(), {'R', 'I', 'F', 'F'}), put(36 + bytes, 4), w.insert(w.end(), {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '});
        put(16, 4), put(1, 2), put(2, 2), put(kRate, 4), put(kRate * 4, 4), put(4, 2), put(16, 2);
        w.insert(w.end(), {'d', 'a', 't', 'a'}), put(bytes, 4);
        for (float v : lr) put(static_cast<uint16_t>(static_cast<int16_t>(std::lround(std::clamp(v, -1.0f, 1.0f) * 32767.0f))), 2);
        const std::string path = (std::filesystem::path(wavDir) / (name + ".wav")).string();
        if (FILE* f = std::fopen(path.c_str(), "wb")) std::fwrite(w.data(), 1, w.size(), f), std::fclose(f), std::printf("##   wrote %s\n", path.c_str());
    };
    struct Mixed {
        std::vector<float> lr;
        std::vector<float> steps;  // s each foot came down
    };
    auto walk = [&](const std::function<bool(Sound&)>& keep) {
        Mixed       m;
        auto        sim = std::make_unique<Simulation>();
        SimOptions  opt;
        std::string err;
        opt.level     = "scene:maps/terrain_demo/scene.json";
        opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
        if (!sim->Init(opt, &err)) return m;
        SoundDirector      director;
        std::vector<Sound> now;
        const int          perFrame = kRate / 60;
        for (int i = 0; i < 7 * 60; ++i) {
            PlayerControls c;
            if (i > 30) c.move = {0.0f, 1.0f}, c.walk = i < 4 * 60;  // a walk, then a run
            sim->Step(c, kDt);
            const Character& p   = sim->Player();
            const glm::vec3  ear = p.HeadWorld() + kUp * 0.6f - p.Forward() * 3.5f;
            now.clear();
            director.Step(*sim, ear, kDt, now);
            std::vector<Sound> kept;
            for (Sound& s : now) {
                if (!keep(s)) continue;
                if (s.cue >= Cue::StepWalk && s.cue <= Cue::StepRunBack) m.steps.push_back(static_cast<float>(i) * kDt);
                kept.push_back(s);
            }
            audio.SetListener(ear, p.Forward());
            audio.SetRoom(director.Room());
            audio.Play(kept);
            const size_t at = m.lr.size();
            m.lr.resize(at + static_cast<size_t>(perFrame) * 2);
            d->Render(m.lr.data() + at, perFrame);
            audio.Update(kDt);
        }
        Mix(*d, 1.5f);  // (what is still sounding dies away before the next)
        return m;
    };
    // Of each step: its loudest 60 ms, and what is left 0.2 to 0.35 s on (before the next).
    auto ends = [&](const Mixed& m, const std::vector<float>& at) {
        auto rms = [&](float a, float b) {
            const size_t from = static_cast<size_t>(a * kRate), to = std::min(m.lr.size() / 2, static_cast<size_t>(b * kRate));
            double       s    = 0.0;
            for (size_t i = from; i < to; ++i) s += double(m.lr[i * 2]) * m.lr[i * 2] + double(m.lr[i * 2 + 1]) * m.lr[i * 2 + 1];
            return to > from ? std::sqrt(s / double(to - from)) : 0.0;
        };
        double step = 0.0, left = 0.0;
        int    n    = 0;
        for (size_t k = 0; k + 1 < at.size(); ++k) {
            if (at[k + 1] - at[k] < 0.36f) continue;  // (running: the next step is already there)
            step += rms(at[k], at[k] + 0.06f), left += rms(at[k] + 0.2f, at[k] + 0.35f), ++n;
        }
        return std::pair<float, int>{n ? static_cast<float>(20.0 * std::log10(std::max(left, 1e-9) / std::max(step, 1e-9))) : 0.0f, n};
    };
    const Mixed played   = walk([](Sound&) { return true; });
    const Mixed noCloth  = walk([](Sound& s) { return s.cue != Cue::Cloth; });
    const Mixed concrete = walk([](Sound& s) { return s.ground = Ground::Concrete, true; });
    const Mixed cloth    = walk([](Sound& s) { return s.cue == Cue::Cloth; });
    r.Min("walking the terrain demo: steps", static_cast<float>(played.steps.size()), 10.0f);
    const auto a = ends(played, played.steps), b = ends(noCloth, noCloth.steps), c = ends(concrete, concrete.steps), e = ends(cloth, played.steps);
    std::printf("##   0.2-0.35 s after a step, against the step: as played %.1f dB (%d steps), no cloth %.1f dB, concrete set %.1f dB, cloth alone %.1f dB\n", a.first, a.second, b.first,
                c.first, e.first);
    r.Max("as played: a step is over before the next (0.2-0.35 s on, against the step)", a.first, -20.0f, "dB");
    // The hum at the end of each step (2026-12-07): what is under 150 Hz 0.2-0.35 s on, against the
    // step. (The cloth pack's rumble rang on there; the steps themselves are over.)
    auto lowOnly = [](std::vector<float> lr) {
        for (int ch = 0; ch < 2; ++ch)
            for (const float q : {0.5412f, 1.3066f}) {  // (a 4th-order Butterworth low-pass at 150 Hz)
                const float w = 6.2831853f * 150.0f / kRate, cw = std::cos(w), al = std::sin(w) / (2.0f * q), a0 = 1.0f + al;
                const float b0 = 0.5f * (1.0f - cw) / a0, b1 = (1.0f - cw) / a0, a1 = -2.0f * cw / a0, a2 = (1.0f - al) / a0;
                float x1 = 0.0f, x2 = 0.0f, y1 = 0.0f, y2 = 0.0f;
                for (size_t i = static_cast<size_t>(ch); i < lr.size(); i += 2) {
                    const float y = b0 * lr[i] + b1 * x1 + b0 * x2 - a1 * y1 - a2 * y2;
                    x2 = x1, x1 = lr[i], y2 = y1, y1 = y, lr[i] = y;
                }
            }
        return lr;
    };
    Mixed lowPlayed = played;
    lowPlayed.lr    = lowOnly(played.lr);
    double step = 0.0, hum = 0.0;
    int    heard = 0;
    for (size_t k = 0; k + 1 < played.steps.size(); ++k) {
        if (played.steps[k + 1] - played.steps[k] < 0.36f) continue;
        auto rms = [&](const std::vector<float>& lr, float from, float to) {
            const size_t i0 = static_cast<size_t>(from * kRate), i1 = std::min(lr.size() / 2, static_cast<size_t>(to * kRate));
            double       s  = 0.0;
            for (size_t i = i0; i < i1; ++i) s += double(lr[i * 2]) * lr[i * 2] + double(lr[i * 2 + 1]) * lr[i * 2 + 1];
            return i1 > i0 ? std::sqrt(s / double(i1 - i0)) : 0.0;
        };
        step += rms(played.lr, played.steps[k], played.steps[k] + 0.06f), hum += rms(lowPlayed.lr, played.steps[k] + 0.2f, played.steps[k] + 0.35f), ++heard;
    }
    const float humDb = heard ? static_cast<float>(20.0 * std::log10(std::max(hum, 1e-9) / std::max(step, 1e-9))) : 0.0f;
    std::printf("##   under 150 Hz 0.2-0.35 s after a step, against the step: %.1f dB (%d steps)\n", humDb, heard);
    r.Max("no hum after a step: under 150 Hz 0.2-0.35 s on, against the step (-24 with the rumble)", humDb, -35.0f, "dB");
    write("walk_as_played", played.lr), write("walk_no_cloth", noCloth.lr), write("walk_concrete_set", concrete.lr), write("walk_cloth_alone", cloth.lr);
    audio.Shutdown();
}

// The steps the user picked by hand (2026-12-10): on sand the seven compact steps (three are
// crunches of 40 to 80 ms, under what the pack's sets keep), on dry leaves five, on wood fourteen
// hollow ones; every one of them, picked at random and never the same twice running, each a little
// louder or quieter than the last; and each heard.
void SoundDevicePicked(Simulation&, Report& r) {
    const std::filesystem::path sounds = std::filesystem::path(LOCO_ASSETS_DIR) / "sounds";
    std::error_code             ec;
    if (!std::filesystem::exists(sounds / "passos", ec)) {
        r.Info("recordings: none installed (scripts\\sounds.ps1)", 0.0f);
        return;
    }
    Device d(r, 16);
    if (!d.ok) return;
    Audio audio;
    r.True("the loudspeaker starts with the recordings", audio.Init(sounds.string()) && audio.Ready());
    audio.SetListener({0.0f, 1.6f, 0.0f}, {0.0f, 0.0f, 1.0f});
    for (const auto& [ground, prefix, want] : {std::tuple{Ground::Sand, "footstep_sand_compact_step_", 7}, std::tuple{Ground::Leaves, "footstep_leaves_step_", 5},
                                                std::tuple{Ground::Wood, "footstep_wood_hollow_step_", 14}, std::tuple{Ground::Gravel, "footstep_gravel_", 19}}) {
        const std::string on = std::string(Info(ground).name) + ": ";
        r.Near((on + "the user's steps, every one kept").c_str(), static_cast<float>(audio.GroundRecordings(ground, false)), static_cast<float>(want), 0.0f);
        r.Min((on + "its scrapes there").c_str(), static_cast<float>(audio.GroundRecordings(ground, true)), 1.0f);
        std::map<std::string, std::vector<float>> heard;  // each file: the loudest 20 ms of each time it played, dB
        std::string was;
        int         twice = 0, foreign = 0;
        float       lo = 1e9f, hi = -1e9f;
        const int   plays = 12 * want;
        for (int i = 0; i < plays; ++i) {
            Sound s;
            s.cue = Cue::StepWalk, s.pos = {0.0f, 0.0f, 1.5f}, s.ground = ground;
            audio.Play({s});
            const std::string file = std::filesystem::path(audio.LastFootRecording()).filename().string();
            twice += file == was ? 1 : 0, was = file;
            foreign += file.rfind(prefix, 0) == 0 ? 0 : 1;
            lo = std::min(lo, audio.LastFootLevelDb()), hi = std::max(hi, audio.LastFootLevelDb());
            const Heard2 out  = Mix(*d, 0.45f);
            float        loud = 0.0f;
            for (size_t at = 0; at + kRate / 50 <= out.Frames(); at += kRate / 200) loud = std::max(loud, std::max(out.Rms(0, at, at + kRate / 50), out.Rms(1, at, at + kRate / 50)));
            heard[file].push_back(20.0f * std::log10(std::max(loud, 1e-9f)));
        }
        r.Near((on + "all of them played in " + std::to_string(plays) + " steps").c_str(), static_cast<float>(heard.size()), static_cast<float>(want), 0.0f);
        r.Near((on + "never the same recording twice running").c_str(), static_cast<float>(twice), 0.0f, 0.0f);
        r.Near((on + "none but those").c_str(), static_cast<float>(foreign), 0.0f, 0.0f);
        r.Max((on + "each step's own level: no more than 2 dB under").c_str(), -lo, 2.0f, "dB");
        r.Max("... nor over", hi, 2.0f, "dB");
        r.Min("... and it does vary: spread over most of those 4 dB", hi - lo, 3.0f, "dB");
        float quietest = 1e9f, loudest = -1e9f;
        for (const auto& [file, db] : heard) {
            float sum = 0.0f;
            for (float v : db) sum += v;
            const float mean = sum / static_cast<float>(db.size());
            quietest = std::min(quietest, mean), loudest = std::max(loudest, mean);
            std::printf("##   %s: played %zu times, loudest 20 ms %.1f dB\n", file.c_str(), db.size(), mean);
            r.Min(("heard: " + file).c_str(), mean, -50.0f, "dB");
        }
        std::printf("##   %sloudest 20 ms on average: %.1f dB apart\n", on.c_str(), loudest - quietest);
    }
    // A stop from a run (Scuff) and a sharp turn (Pivot) on gravel: its three deep scrapes, never a step.
    std::map<std::string, int> scraped;
    int                        notScrape = 0;
    for (int i = 0; i < 24; ++i) {
        Sound s;
        s.cue = i % 2 ? Cue::Pivot : Cue::Scuff, s.pos = {0.0f, 0.0f, 1.5f}, s.ground = Ground::Gravel;
        audio.Play({s});
        const std::string file = std::filesystem::path(audio.LastFootRecording()).filename().string();
        ++scraped[file], notScrape += file.rfind("footstep_gravel_deep_scuff_", 0) == 0 ? 0 : 1;
        Mix(*d, 0.6f);
    }
    r.Near("gravel: a stop or a turn plays one of its scrapes, never a step", static_cast<float>(notScrape), 0.0f, 0.0f);
    r.Near("... all three of them", static_cast<float>(scraped.size()), 3.0f, 0.0f);
    audio.Shutdown();
}

}  // namespace

std::vector<kit::Scenario> AcousticsScenarios();  // (ScenariosAcoustics.cpp)

std::vector<kit::Scenario> SoundDeviceScenarios() {
    std::vector<kit::Scenario> all = AcousticsScenarios();
    for (auto& sc : std::vector<kit::Scenario>{
        {"sound_device_open", SoundDeviceOpen},         {"sound_device_pan", SoundDevicePan},   {"sound_device_distance", SoundDeviceDistance},
        {"sound_device_lowpass", SoundDeviceLowpass},   {"sound_device_time", SoundDeviceTime}, {"sound_device_voices", SoundDeviceVoices},
        {"sound_device_game", SoundDeviceGame},       {"sound_device_reverb", SoundDeviceReverb}, {"sound_device_tail", SoundDeviceTail},
        {"sound_device_walk", SoundDeviceWalk}, {"sound_device_steps", SoundDeviceSteps}, {"sound_device_picked", SoundDevicePicked},
         })
        all.push_back(sc);
    return all;
}
