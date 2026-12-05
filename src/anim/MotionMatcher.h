#pragma once
/**
 * MotionDatabase - motion matching over the locomotion clips.
 *
 * Every frame of every locomotion clip (the cycles, the turns on the move, the idle) is described
 * by a few numbers, its features:
 *   - where its root goes over the next second (three points, 0.33, 0.67 and 1 s ahead) and which
 *     way it faces at each of them, from where it is now;
 *   - where the feet are and how fast they go over the ground, and how fast the hips go.
 * The character asks with the same numbers: the trajectory its capsule is about to take (the
 * spring's own prediction, so the capsule keeps answering the stick) and the pose it plays now.
 * The frame nearest to that, each number scaled by how much it varies over the clips and by a
 * weight, is the one to play next.
 *
 * All in the root's frame (+Z the way the root faces, +X its left) and in game seconds: a clip
 * played at a rate other than 1 is described as it is played.
 */

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "anim/Clip.h"

namespace loco {

class MotionDatabase {
   public:
    static constexpr int   kTraj = 3;
    static constexpr float kTrajTimes[kTraj] = {0.33f, 0.67f, 1.0f};  // s ahead, game time
    enum Group { kTrajPos, kTrajDir, kFootPos, kFootVel, kHipVel, kGroups };
    static constexpr int kGroupStart[kGroups + 1] = {0, 6, 12, 18, 24, 27};
    static constexpr int kDims = 27;
    static const char*   GroupName(int g);

    enum Tag : uint32_t {
        kFree  = 1u,   // played moving freely (the body faces the way it goes)
        kAim   = 2u,   // played with the facing held (aiming: the legs strafe)
        kIdle  = 4u,
        kCycle = 8u,   // a looping gait
        kTurn  = 16u,  // a turn on the move
        kStart = 32u,  // setting off from a stand (and turning round to, the reface starts)
        kStop  = 64u,  // coming to a stand
        kPivot = 128u, // turning round on the move (strafing: the legs go back the way they came)
    };

    struct Entry {
        const Clip* clip = nullptr;
        std::string slot;
        float       rate  = 1.0f;  // clip seconds per game second
        uint32_t    tags  = 0;
        int         first = 0, count = 0;  // its frames in the database
        float       last  = 0.0f;          // clip time of its last frame a search may land on
        // A looping gait run round a curve: the root turned this much more per game second than
        // the clip turns it (radians, + to the left). No clip records every curve a stick and a
        // camera draw; the gait bent is what a body running it does.
        float bend = 0.0f;
        float bias = 0.0f;  // added to every cost of its frames (SetBias)
    };
    struct Frame {
        int   entry = -1;
        float time  = 0.0f;  // clip seconds
    };
    struct Result {
        int   frame = -1;
        float cost  = 1e30f;
        float group[kGroups] = {};
        float bias           = 0.0f;  // (in cost)
    };

    void Clear();
    void Add(const Clip* clip, const std::string& slot, float rate, uint32_t tags, float bend = 0.0f);
    // A cost added to the frames of every entry tagged with any of `tags` (scaled units).
    void SetBias(uint32_t tags, float bias);
    // Reads every entry's frames (`hz` of them per game second) and scales the features.
    void Build(const Skeleton& sk, float hz = 30.0f);
    bool Empty() const { return frames_.empty(); }

    // The features of `entry` at clip time `t`, as they are (metres, metres per second).
    void Features(const Skeleton& sk, int entry, float t, float out[kDims]) const;
    // Where the root of `entry` is `ahead` game seconds after clip time `t`, in the root's frame at
    // `t` (a clip that ends goes on as it ended).
    Xform Future(int entry, float t, float ahead) const;
    // What is left of a clip that ends, from clip time `t`: where its root comes to rest and how far
    // it turns till then, in the root's frame at `t`. Distance matching: a stop is played by the way
    // left to where the capsule comes to rest, not by the clock.
    Xform Rest(int entry, float t) const;
    // The frame of a stop (entries tagged with any of `mask` and with kStop, turning less than
    // `maxTurn` radians from there on) whose feet are nearest to those of `pose` (features as they
    // are, not scaled; the groups in `use`), with about `left` still to go (root's frame, metres)
    // at about `speed` (m/s). `miss`: how far its way left is from the one asked for (m).
    Result SearchStop(const glm::vec3& left, float speed, const float pose[kDims], uint32_t mask, uint32_t use, float maxTurn, float* miss = nullptr) const;

    // Scaled: what the search compares (each group divided by its spread, times its weight).
    void Normalize(const float raw[kDims], float out[kDims]) const;
    void SetWeights(const float w[kGroups]);
    const float* Weights() const { return weights_; }

    // The frame nearest to `query` (scaled) among the entries tagged with any of `mask`. Groups
    // left out of `use` (a bit per Group) are not compared: a pose that is not known. `notBefore`
    // (one per entry, or null) keeps the search off an entry's frames before that clip time.
    Result Search(const float query[kDims], uint32_t mask, uint32_t use = 0xffu, int onlyEntry = -1, const float* notBefore = nullptr) const;
    // How far `raw` (a frame's own features, as they are) is from `query` (scaled), group by group,
    // with `entry`'s bias (none if -1).
    Result Cost(const float raw[kDims], const float query[kDims], uint32_t use = 0xffu, int entry = -1) const;

    const std::vector<Entry>& Entries() const { return entries_; }
    const float*              RawFrame(int frame) const { return &raw_[static_cast<size_t>(frame) * kDims]; }
    // The frame of `entry` nearest to clip time `t`.
    int                       FrameNear(int entry, float t) const;
    const Frame&              FrameAt(int i) const { return frames_[static_cast<size_t>(i)]; }
    int                       FrameCount() const { return static_cast<int>(frames_.size()); }

    // One database for every character on the same clips and speeds (built once: tens of ms).
    static std::shared_ptr<MotionDatabase> Shared(const std::string& key);

   private:
    std::vector<Entry> entries_;
    std::vector<Frame> frames_;
    std::vector<float> raw_, norm_;
    float              mean_[kDims]  = {};
    float              spread_[kDims] = {};  // each group's spread, the same for all its numbers
    float              weights_[kGroups] = {1.5f, 1.5f, 0.25f, 0.3f, 0.5f};
    float              hz_ = 30.0f;
    void               Rescale();
};

}  // namespace loco
