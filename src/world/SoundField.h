#pragma once
/**
 * SoundField - the level's acoustics, baked once with the physics' own rays (se::acoustics::Field)
 * and kept in cache/acoustics_<key>.bin: probes on every floor one can stand on, how each place
 * rings (T60 by band, its early and late level, the sky over it, a facade's echo), and which probes
 * see which (the ways a sound goes round walls and through doors). docs/audio_realista.md.
 *
 * The rays see what stands still (Layer::Static): the level's boxes and a scene's meshes by their
 * finish, panes as glass or wood, height-map ground by what is painted there; a tree's crown not at
 * all (sound goes through leaves), nor a door (it moves: the bake takes every door as open, and
 * what a shut one stops is the runtime's), anything else as "generic".
 */

#include <cstdint>
#include <string>

#include <engine/audio/AcousticField.h>

namespace loco {

class Simulation;
enum class Surface;
enum class Ground : uint8_t;

// The engine's material (se::acoustics::Materials()) for a box's finish, and for a kind of ground.
int AcousticMaterial(Surface surface);
int AcousticMaterial(Ground ground);

class SoundField {
   public:
    // For the level the simulation has: read from the cache when it was baked before for the same
    // level and settings, baked (and saved) otherwise. Nothing may move in the physics meanwhile:
    // its rays are read from every thread. `report`: one line of what was done.
    bool Build(Simulation& sim, std::string* report = nullptr);
    bool Build(Simulation& sim, const se::acoustics::BakeSettings& settings, bool useCache, std::string* report = nullptr);
    void Clear() { field_ = {}, key_ = 0; }

    bool                        Ready() const { return !field_.Empty(); }
    const se::acoustics::Field& Field() const { return field_; }
    uint64_t                    Key() const { return key_; }

    // Rays against what stands still, with each surface's material (the bake's and the runtime's).
    static se::acoustics::RayFn Rays(Simulation& sim);
    // The level's own box to bake in, and the rest of the settings for a level.
    static se::acoustics::BakeSettings SettingsFor(Simulation& sim);
    // What the bake is made from: the level's static shapes and the settings.
    static uint64_t KeyOf(Simulation& sim, const se::acoustics::BakeSettings& settings);
    static std::string CachePath(uint64_t key);

   private:
    se::acoustics::Field field_;
    uint64_t             key_ = 0;
};

}  // namespace loco
