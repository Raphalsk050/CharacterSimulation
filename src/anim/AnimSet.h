#pragma once
/**
 * AnimSet - The character's animations, by slot name.
 *
 * This is the single place where animations are swapped: every behaviour asks for a slot
 * ("walk_f", "pistol_aim", "pickup_low" ...) and the set says which file and take fills it.
 * The mapping lives in a JSON file (assets/animsets/<name>.json) that can be edited by hand,
 * from the in-game Animation Set panel, or reloaded while the game runs.
 */

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "anim/Clip.h"
#include "anim/ClipImporter.h"
#include "anim/HingeClean.h"

namespace loco {

struct AnimSlot {
    std::string           name;
    std::string           file;  // relative to the assets folder (or absolute)
    std::string           take;  // empty = the only/longest take
    ClipImportSettings    settings;
    float                 rate = 1.0f;  // playback rate multiplier
    // Its elbows and knees teach the body which way they fold (Ragdoll::Calibrate): false for a
    // clip made on another rig (a pack's), whose joints fold about axes of their own.
    bool                  hinges = true;
    // Files played straight after this one, as one clip ("then": a move its source split in two).
    std::vector<std::string> then;
    // The obstacle a climbing or vaulting clip was made against (m; 0 = the move's usual one).
    float                 obstacle = 0.0f;
    // The set file it was read from, when not this one ("include": another file's clips added).
    std::string           from;
    std::shared_ptr<Clip> clip;         // null when the import failed
    std::string           error;
    ClipImportReport      report;  // what the importer measured (conversion audit included)
};

// A path under the assets folder: the project's, or LOCO_ASSETS_DIR when set (a copy of the game
// taken to another computer, scripts/pack_test.ps1). Absolute paths are left as they are.
std::string AssetPath(const std::string& relative);

class AnimSet {
   public:
    // Reads the character part of the file (model path and height) without importing clips.
    static bool ReadCharacter(const std::string& jsonPath, std::string& modelPath, float& height, std::string* error = nullptr);

    bool Load(const std::string& jsonPath, const Skeleton& sk, std::string* error = nullptr);
    bool Save(const std::string& jsonPath = "") const;
    bool ReloadIfChanged(const Skeleton& sk);  // true when the file on disk changed and was reloaded

    const Clip* Get(const std::string& slot) const;
    float       Rate(const std::string& slot) const;
    bool        Has(const std::string& slot) const { return Get(slot) != nullptr; }
    // Replaces (or creates) a slot and imports it right away.
    bool Assign(const std::string& slot, const std::string& file, const std::string& take, const ClipImportSettings& settings,
                const Skeleton& sk);

    std::vector<AnimSlot>&       Slots() { return slots_; }
    const std::vector<AnimSlot>& Slots() const { return slots_; }
    const std::string&           Path() const { return path_; }
    int                          Version() const { return version_; }  // bumps whenever a clip changes
    int                          FailedCount() const;
    // "hinges": "clean" in the file: every clip is rewritten so that elbows and knees fold on one
    // axis (see HingeClean.h), and the physical body may then give those joints a hinge's limits.
    bool                         HingesClean() const { return cleanHinges_; }
    // Where the last Load got its clips: read from the disk cache (AnimSetCache.cpp) or imported
    // from the files. And a hash of everything it holds, the same both ways (else the cache is wrong).
    bool                         FromCache() const { return fromCache_; }
    uint64_t                     Digest() const { return digest_; }
    const HingeAxes&             Hinges() const { return hinges_; }
    // The pace a set's clips are made at ("speeds": {"walk": 1.73, "jog": 4.7, ...}), where it says:
    // the characters move at it. `fallback` where the set does not say.
    float                        Speed(const std::string& gait, float fallback) const {
        auto it = speeds_.find(gait);
        return it == speeds_.end() ? fallback : it->second;
    }

    // Runs work(i) for every i below n on up to `threads` threads, this one among them.
    static void ParallelFor(size_t n, int threads, const std::function<void(size_t)>& work);
    // How many threads an import uses: the cores, or LOCO_ANIM_THREADS (1: one after another).
    static int ImportThreads();

   private:
    void Import(AnimSlot& slot, const Skeleton& sk);
    void ImportSlot(AnimSlot& slot, const Skeleton& sk) const;
    void ImportAll(const Skeleton& sk);
    // The disk cache of the imported clips (AnimSetCache.cpp). The key is 0 when the cache is off.
    uint64_t             CacheKey(const Skeleton& sk, const std::vector<std::string>& setFiles) const;
    bool                 ReadCache(uint64_t key);
    void                 WriteCache(uint64_t key);
    std::vector<uint8_t> Serialize() const;
    bool                 Deserialize(const uint8_t* data, size_t size);

    std::vector<AnimSlot>           slots_;
    std::vector<std::string>        includes_;  // "include": as written in the file
    std::string                     path_, model_;
    float                           height_  = 1.8f;
    int                             version_ = 0;
    bool                            cleanHinges_ = false, hingesMeasured_ = false, fromCache_ = false;
    uint64_t                        digest_ = 0;
    HingeAxes                       hinges_;
    std::map<std::string, float>    speeds_;
    std::filesystem::file_time_type stamp_{};
};

}  // namespace loco
