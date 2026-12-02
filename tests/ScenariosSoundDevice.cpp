// The loudspeaker itself (the engine's se::AudioSystem, and app/Audio.cpp on it), checked by ear
// without one: OpenAL mixes into memory (its loopback device) and the samples are measured. Which
// side a sound comes from and that turning round swaps it, what distance takes, the low-pass taking
// the treble and not the bass, a sound starting late by its delay, pitch and Doppler moving the
// frequency, which sound gives its voice up when all are busy; and the game's own sounds (a car to
// one side, a knock far off) arriving where, when and how they should. Nothing is heard.
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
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
        d->SetReverb(room);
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
    d->SetReverb(none);
}

}  // namespace

std::vector<kit::Scenario> SoundDeviceScenarios() {
    return {
        {"sound_device_open", SoundDeviceOpen},         {"sound_device_pan", SoundDevicePan},   {"sound_device_distance", SoundDeviceDistance},
        {"sound_device_lowpass", SoundDeviceLowpass},   {"sound_device_time", SoundDeviceTime}, {"sound_device_voices", SoundDeviceVoices},
        {"sound_device_game", SoundDeviceGame},       {"sound_device_reverb", SoundDeviceReverb},
    };
}
