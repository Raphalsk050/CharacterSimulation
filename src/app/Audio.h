#pragma once
/**
 * Audio - The loudspeaker: plays what world/Sound.h says there is to hear.
 *
 * The recordings are read once from assets/sounds/<cue>/ (scripts/sounds.ps1 fills it); each sound
 * asked for plays one of its cue's recordings (never the same twice running), a little higher or
 * lower each time, placed left or right of the listener, as loud, as dull and as late as its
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

namespace loco {

// How much of the treble OpenAL's low-pass lets through for air that has taken everything above
// `cutoff` Hz (0: nothing taken).
float AirLowpass(float cutoff);

class Audio {
   public:
    Audio();
    ~Audio();
    // False: no device, or nothing to play. `soundsDir`: the folder with one folder a cue.
    bool Init(const std::string& soundsDir);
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

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace loco
