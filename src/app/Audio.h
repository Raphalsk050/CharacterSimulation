#pragma once
/**
 * Audio - The loudspeaker: plays what world/Sound.h says there is to hear.
 *
 * The recordings are read once from assets/sounds/<cue>/ (scripts/sounds.ps1 fills it); each sound
 * asked for plays one of its cue's recordings (never the same twice running), a little higher or
 * lower each time (a foot's also a little louder or quieter), placed left or right of the listener, as loud, as dull and as late as its
 * distance makes it. Three things are made instead of recorded, because no pack had them: an
 * engine (two loops, low and high in the revs, each played at the pitch of the revs and mixed by
 * them), tyres sliding, and a car's body taking a knock.
 *
 * The engine's sound plays it (se::AudioSystem, OpenAL Soft): each sound placed where it is, so it
 * comes from the left or right, in front or behind (with HRTF on headphones). With no sound card,
 * or no OpenAL32.dll beside the program, it does nothing and says so once. If an AudioSystem is
 * already running (a test's, mixing into memory) it plays on that one.
 */

#include <memory>
#include <string>
#include <vector>

#include "world/Sound.h"

namespace se {
struct ReverbDesc;
}

namespace loco {

// How much of the treble OpenAL's low-pass lets through for air that has taken everything above
// `cutoff` Hz (0: nothing taken).
float AirLowpass(float cutoff);
// What `metres` of air leave of the low, middle and high bands (se::acoustics::AirGains).
glm::vec3 AirBands(float metres);

// One recording of a footstep, measured to make a set of them alike (the surface pack is uneven:
// a mud step that is a puddle's plop, a lead-in before the foot lands, a long hiss after it, levels
// 20 dB apart).
struct StepLook {
    size_t start = 0, end = 0;  // the samples played: from just before it comes within 20 dB of its peak to where it is 30 dB under (0.45 s at most)
    float  level    = -99.0f;   // dB, RMS of the part within 20 dB of its peak
    float  low      = 0.0f;     // that part's share of energy under 400 Hz
    float  high     = 0.0f;     // ... over 2 kHz
    float  centroid = 0.0f;     // Hz
    float  flatness = 0.0f;     // 0 a tone .. 1 noise (100 Hz to 8 kHz)
    float  active   = 0.0f;     // s within 20 dB of its peak
};
StepLook LookAtStep(const int16_t* mono, size_t frames, int rate);
// Takes what is under `hz` out of a recording (Butterworth, 4th order: 24 dB an octave), in place.
// 0, or `hz` past the top of what the rate holds: nothing done.
void HighPass(std::vector<int16_t>& samples, int rate, float hz);
// The ones of a set that are not like the rest (by timbre, by how long they last), from the set's
// median: true to leave out. Fewer than 4: none. Never more than half.
std::vector<bool> OddOnesOut(const std::vector<StepLook>& set);

// The reverberation Audio::SetRoom gives a space as SoundDirector measured it.
se::ReverbDesc ReverbFor(const Acoustics& room);

class Audio {
   public:
    Audio();
    ~Audio();
    // False: no device, or nothing to play. `soundsDir`: the folder with one folder a cue.
    bool Init(const std::string& soundsDir);
    // Instead of the sound card: what the game would play mixed into memory, a frame's worth after
    // each Update, and written to `wavPath` (stereo, 48 kHz, 16 bit) at Shutdown. Nothing is heard.
    // `hrtf` 1 on, 0 off, -1 as OpenAL decides (as a sound card would).
    bool InitRecording(const std::string& soundsDir, const std::string& wavPath, int hrtf = -1);
    void Shutdown();
    bool Ready() const;

    void SetListener(const glm::vec3& pos, const glm::vec3& forward);
    void Play(const std::vector<Sound>& sounds);
    void Engines(const std::vector<EngineSound>& engines);
    // The space the listener is in: its reverberation (SoundDirector::Room).
    void SetRoom(const Acoustics& room);
    // The listener `depth` m under water (0: in the air): the air's sounds come faint and dull,
    // the water's own are heard, and the sea rumbles.
    void SetUnderwater(float depth);
    bool Underwater() const;
    // Sounds on their way come due; loops are moved with the listener.
    void Update(float dt);

    void  SetVolume(float volume);  // 0..1
    float Volume() const;
    void  SetMuted(bool muted);
    bool  Muted() const;
    int   Recordings() const;  // read at Init
    int   Playing() const;     // voices sounding now
    // The surface pack's recordings kept for a ground (its steps, or its scrapes).
    int GroundRecordings(Ground ground, bool scrapes) const;
    // The last foot sound: the surface pack's file it played ("" the concrete set), and the level
    // it was given on top of its own (dB, up to 2 either way).
    const std::string& LastFootRecording() const;
    float              LastFootLevelDb() const;

   private:
    bool Open(const std::string& soundsDir);
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace loco
