// AnimSet's disk cache: the clips of a set, once imported, kept in the engine's DiskCache (kind
// "anims") and read back at the next start instead of parsing some 440 animation files and baking
// each onto the skeleton (12 s of every start, 2026-12-07).
//
// The key is a hash of everything the clips are made of: the bytes of the set's files and of every
// file a clip reads, the skeleton they are baked onto, the source code that bakes them
// (LOCO_ANIM_CODE_HASH, written by cmake/anim_code_hash.cmake) and assimp's version. Any of them
// changed is another key: the set is imported again and kept under it.
//
// Reading 650 MB of clip files to hash them would cost seconds itself, so each file's hash is kept
// with its size and time ("animstamp"), and only a file whose size or time changed is read again.
// (One touched but not changed hashes the same: the clips are still read from the cache.)
//
// What Load gives out is the same read or imported: AnimSet::Digest() is a hash of it, and it is
// added to DiskCache::Tally (scripts\load_times.ps1 -CacheCheck, `loco_tests load_anims`).
#include <assimp/version.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <unordered_map>

#include "anim/AnimCodeHash.h"
#include "anim/AnimSet.h"
#include "engine/core/DiskCache.h"
#include "engine/core/LoadProfile.h"

namespace loco {

namespace {

namespace fs = std::filesystem;

constexpr const char* kKind      = "anims";
constexpr const char* kStampKind = "animstamp";
constexpr uint32_t    kVersion   = 1;
constexpr int         kKept      = 3;  // sets kept in the folder (another set, a build of other code)

// A field added to one of these must be added to its list below, or it is read back as its default.
// (Sizes of an MSVC x64 release build: a debug build's strings and vectors are larger.)
#if defined(_MSC_VER) && defined(_WIN64) && !defined(_DEBUG)
static_assert(sizeof(Clip) == 400 && sizeof(ClipImportReport) == 192 && sizeof(HingeAxes) == 116,
              "Clip, ClipImportReport or HingeAxes changed: put the new field in its list in AnimSetCache.cpp");
#endif

// One list of fields for both ways, so that what is written is what is read.
struct Out {
    se::BlobWriter& w;
    void            operator()(const std::string& s) { w.Str(s); }
    template <class T>
    void operator()(const std::vector<T>& v) { w.Vec(v); }
    template <class T>
    void operator()(const T& v) { w.Pod(v); }
};
struct In {
    se::BlobReader& r;
    void            operator()(std::string& s) { r.Str(s); }
    template <class T>
    void operator()(std::vector<T>& v) { r.Vec(v); }
    template <class T>
    void operator()(T& v) { r.Pod(v); }
};

template <class IO, class R>
void ReportFields(IO& io, R& r) {
    io(r.ok), io(r.error), io(r.channels), io(r.matchedBones), io(r.sourceDuration), io(r.hipHeightRatio), io(r.loopClosed);
    io(r.hipHeightRatioEnd), io(r.lifted), io(r.turnedAbout), io(r.loopSnapped), io(r.rootPulled), io(r.liftedBone), io(r.converted);
    io(r.hingeRoll), io(r.limbDirError), io(r.torsoDirError), io(r.torsoLow), io(r.torsoHigh), io(r.hipHeightError), io(r.referenceTime);
    io(r.referenceScore), io(r.handTwistError), io(r.footTwistError), io(r.handShapeError), io(r.footShapeError), io(r.handGapSource);
    io(r.handGapError), io(r.armAdjust), io(r.legAdjust), io(r.footHeightFix);
}

template <class IO, class C>
void ClipFields(IO& io, C& c) {
    io(c.name), io(c.path), io(c.loop), io(c.sampleRate), io(c.duration), io(c.frames), io(c.boneCount);
    io(c.rot), io(c.posBones), io(c.pos), io(c.socket), io(c.motion);
    for (int s = 0; s < 2; ++s) io(c.contact[s]), io(c.stance[s]), io(c.footHeight[s]);
    io(c.footFloor), io(c.inPlace), io(c.speed), io(c.velocity), io(c.turnRate), io(c.strideTime), io(c.phaseOffset), io(c.maxFootSlide), io(c.grade);
}

template <class IO, class H>
void HingeFields(IO& io, H& h) {
    io(h.upper), io(h.lower), io(h.samples), io(h.valid);
}

// Everything of the skeleton that a clip's baking reads (bones, the humanoid map, sizes, the skin
// the floor is found with, the source's axes).
uint64_t SkeletonSignature(const Skeleton& sk) {
    se::Hasher h;
    for (const Bone& b : sk.Bones()) h.Str(b.name).Pod(b.parent).Pod(b.bindLocal).Pod(b.bindGlobal);
    const HumanoidMap& m = sk.Map();
    h.Vec(sk.Order()).Pod(m.hips).Pod(m.chest).Pod(m.neck).Pod(m.head).Pod(m.clavicle).Pod(m.upperArm).Pod(m.lowerArm).Pod(m.hand);
    h.Pod(m.thigh).Pod(m.calf).Pod(m.foot).Pod(m.toe).Pod(m.finger).Vec(m.spineChain).Vec(m.neckChain);
    h.Pod(sk.Height()).Pod(sk.UnitScale()).Pod(sk.BindScale());
    for (int s = 0; s < 2; ++s) {
        const Side side = static_cast<Side>(s);
        h.Pod(sk.LegLength(side)).Pod(sk.AnkleHeight(side)).Vec(sk.ShoulderSkin(side).vertices).Vec(sk.ShoulderSkin(side).triangles);
    }
    h.Vec(sk.BodySkin()).Pod(sk.SourceToChar()).Pod(sk.SourceToCharRot()).Pod(sk.SourceRootBind()).Pod(sk.GlobalInverse());
    return h.Value();
}

struct Stamp {
    uint64_t size = 0;
    int64_t  time = 0;
    uint64_t hash = 0;
};

uint64_t StampKey(const std::string& setPath) { return se::Hasher().Str("animstamp").Str(fs::path(setPath).lexically_normal().generic_string()).Value(); }

std::unordered_map<std::string, Stamp> ReadStamps(uint64_t key) {
    std::unordered_map<std::string, Stamp> out;
    se::CacheBlob                          blob = se::DiskCache::Open(kStampKind, kVersion, key);
    if (!blob) return out;
    se::BlobReader r(blob.Data(), blob.Size());
    uint64_t       n = 0;
    r.Pod(n);
    for (uint64_t i = 0; i < n && r.Ok(); ++i) {
        std::string path;
        Stamp       s;
        r.Str(path), r.Pod(s.size), r.Pod(s.time), r.Pod(s.hash);
        if (r.Ok()) out[path] = s;
    }
    if (!r.AtEnd()) out.clear();
    return out;
}

// The folder keeps the newest few sets (each some 100 MB), and no file left half written by a run
// that was stopped while writing one.
void PruneSets(uint64_t keep) {
    std::error_code ec;
    const fs::path  dir  = se::DiskCache::PathFor(kKind, kVersion, keep).parent_path();
    const fs::path  mine = se::DiskCache::PathFor(kKind, kVersion, keep).filename();
    std::vector<std::pair<fs::file_time_type, fs::path>> sets;
    const auto now = fs::file_time_type::clock::now();
    for (const fs::directory_entry& e : fs::directory_iterator(dir, ec)) {
        if (!e.is_regular_file(ec)) continue;
        const fs::file_time_type t = e.last_write_time(ec);
        if (e.path().extension() == ".bin") {
            if (e.path().filename() != mine) sets.emplace_back(t, e.path());
        } else if (e.path().filename().string().find(".tmp") != std::string::npos && now - t > std::chrono::hours(1)) {
            fs::remove(e.path(), ec);
        }
    }
    std::sort(sets.begin(), sets.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    for (size_t i = kKept - 1; i < sets.size(); ++i) fs::remove(sets[i].second, ec);
}

}  // namespace

uint64_t AnimSet::CacheKey(const Skeleton& sk, const std::vector<std::string>& setFiles) const {
    if (se::DiskCache::GetMode() == se::DiskCache::Mode::Off) return 0;
    SE_LOAD_SCOPE("anim: cache key (files stamped, new ones hashed)");
    std::vector<std::string> files;
    for (const std::string& f : setFiles) files.push_back(fs::path(f).lexically_normal().generic_string());
    for (const AnimSlot& s : slots_) {
        files.push_back(AssetPath(s.file));
        for (const std::string& t : s.then) files.push_back(AssetPath(t));
        if (!s.settings.sourceRig.empty()) files.push_back(AssetPath(s.settings.sourceRig));
    }
    std::sort(files.begin(), files.end());
    files.erase(std::unique(files.begin(), files.end()), files.end());

    const uint64_t                               stampKey = StampKey(path_);
    const std::unordered_map<std::string, Stamp> known    = ReadStamps(stampKey);
    std::vector<Stamp>                           now(files.size());
    std::vector<char>                            found(files.size(), 0);
    std::vector<size_t>                          toHash;
    for (size_t i = 0; i < files.size(); ++i) {
        std::error_code       ec;
        fs::directory_entry e(files[i], ec);  // (one look at the file: its size and time together)
        if (ec || !e.is_regular_file(ec)) continue;
        now[i].size = e.file_size(ec);
        now[i].time = static_cast<int64_t>(e.last_write_time(ec).time_since_epoch().count());
        if (ec) continue;
        found[i] = 1;
        auto it  = known.find(files[i]);
        if (it != known.end() && it->second.size == now[i].size && it->second.time == now[i].time) now[i].hash = it->second.hash;
        else toHash.push_back(i);
    }
    ParallelFor(toHash.size(), ImportThreads(), [&](size_t k) {
        const size_t i = toHash[k];
        if (!se::DiskCache::FileHash(files[i], now[i].hash)) found[i] = 0;
    });
    if (!toHash.empty()) {
        se::BlobWriter w;
        w.Pod(static_cast<uint64_t>(std::count(found.begin(), found.end(), 1)));
        for (size_t i = 0; i < files.size(); ++i) {
            if (found[i]) w.Str(files[i]), w.Pod(now[i].size), w.Pod(now[i].time), w.Pod(now[i].hash);
        }
        se::DiskCache::Write(kStampKind, kVersion, stampKey, w.bytes.data(), w.bytes.size());
    }

    se::Hasher h;
    h.Str("loco anims").Pod(static_cast<uint64_t>(LOCO_ANIM_CODE_HASH)).Pod(SkeletonSignature(sk));
    h.Pod(aiGetVersionMajor()).Pod(aiGetVersionMinor()).Pod(aiGetVersionPatch()).Pod(aiGetVersionRevision());
    for (size_t i = 0; i < files.size(); ++i) h.Str(files[i]).Pod(found[i]).Pod(found[i] ? now[i].hash : 0);
    return std::max<uint64_t>(h.Value(), 1);
}

std::vector<uint8_t> AnimSet::Serialize() const {
    se::BlobWriter w;
    Out            out{w};
    w.Pod(static_cast<uint64_t>(slots_.size()));
    for (const AnimSlot& s : slots_) {
        out(s.name), out(s.error);
        ReportFields(out, s.report);
        w.Pod(static_cast<uint8_t>(s.clip != nullptr));
        if (s.clip) ClipFields(out, *s.clip);
    }
    HingeFields(out, hinges_);
    w.Pod(hingesMeasured_);
    return std::move(w.bytes);
}

bool AnimSet::Deserialize(const uint8_t* data, size_t size) {
    se::BlobReader r(data, size);
    In             in{r};
    uint64_t       n = 0;
    if (!r.Pod(n) || n != slots_.size()) return false;
    struct Read {
        std::string           error;
        ClipImportReport      report;
        std::shared_ptr<Clip> clip;
    };
    std::vector<Read> got(slots_.size());
    for (size_t i = 0; i < slots_.size() && r.Ok(); ++i) {
        std::string name;
        uint8_t     has = 0;
        in(name), in(got[i].error);
        ReportFields(in, got[i].report);
        r.Pod(has);
        if (!r.Ok() || name != slots_[i].name) return false;
        if (has) {
            got[i].clip = std::make_shared<Clip>();
            ClipFields(in, *got[i].clip);
        }
    }
    HingeAxes hinges;
    bool      measured = false;
    HingeFields(in, hinges);
    r.Pod(measured);
    if (!r.AtEnd()) return false;
    for (size_t i = 0; i < slots_.size(); ++i) {
        slots_[i].error  = std::move(got[i].error);
        slots_[i].report = std::move(got[i].report);
        slots_[i].clip   = std::move(got[i].clip);
    }
    hinges_         = hinges;
    hingesMeasured_ = measured;
    return true;
}

bool AnimSet::ReadCache(uint64_t key) {
    if (!key) return false;
    SE_LOAD_SCOPE("anim: cache looked in (clips read when there)");
    se::CacheBlob blob = se::DiskCache::Open(kKind, kVersion, key);
    if (!blob || !Deserialize(blob.Data(), blob.Size())) return false;
    digest_ = se::Hash64(blob.Data(), blob.Size());
    se::DiskCache::Tally(blob.Data(), blob.Size());
    return true;
}

void AnimSet::WriteCache(uint64_t key) {
    SE_LOAD_SCOPE("anim: clips serialized (digest, cache written)");
    const std::vector<uint8_t> bytes = Serialize();
    digest_                          = se::Hash64(bytes.data(), bytes.size());
    se::DiskCache::Tally(bytes.data(), bytes.size());
    if (key && se::DiskCache::Write(kKind, kVersion, key, bytes.data(), bytes.size())) PruneSets(key);
}

}  // namespace loco
