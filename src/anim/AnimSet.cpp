#include "anim/AnimSet.h"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <iterator>
#include <fstream>
#include <numeric>
#include <thread>

#include "core/Json.h"

namespace loco {

namespace {

RootMotionMode ParseRoot(const std::string& s) {
    if (s == "linear") return RootMotionMode::Linear;
    if (s == "smooth") return RootMotionMode::Smooth;
    if (s == "none") return RootMotionMode::None;
    return RootMotionMode::Auto;
}
const char* RootName(RootMotionMode m) {
    switch (m) {
        case RootMotionMode::Linear: return "linear";
        case RootMotionMode::Smooth: return "smooth";
        case RootMotionMode::None: return "none";
        default: return "auto";
    }
}

// A number no other set has had, nor this one before: what is built from the clips and kept by
// set and version (the motion database) is never taken for another set's. (Counted up from 0 in
// each set, the next level's set, at the same address with as many clips, had the same version,
// and its characters played the clips of the level before, freed.)
int NextVersion() {
    static std::atomic<int> serial{0};
    return ++serial;
}

}  // namespace

std::string AssetPath(const std::string& relative) {
    static const std::string root = [] {
        const char* dir = std::getenv("LOCO_ASSETS_DIR");
        return std::string(dir && *dir ? dir : LOCO_ASSETS_DIR);
    }();
    if (relative.empty()) return relative;
    std::filesystem::path p(relative);
    if (p.is_absolute()) return relative;
    return (std::filesystem::path(root) / p).generic_string();
}

bool AnimSet::ReadCharacter(const std::string& jsonPath, std::string& modelPath, float& height, std::string* error) {
    Json j;
    if (!Json::ParseFile(jsonPath, j, error)) return false;
    modelPath = j["model"].Str();
    height    = j["height"].Float(0.0f);
    if (modelPath.empty() && error) *error = "animset has no \"model\"";
    return !modelPath.empty();
}

void AnimSet::Import(AnimSlot& slot, const Skeleton& sk) {
    ImportSlot(slot, sk);
    version_ = NextVersion();
}

void AnimSet::ImportSlot(AnimSlot& slot, const Skeleton& sk) const {
    ClipImportSettings s = slot.settings;
    if (!s.sourceRig.empty()) s.sourceRig = AssetPath(s.sourceRig);
    ClipImportReport rep;
    slot.clip  = ImportClip(AssetPath(slot.file), sk, s, &rep, slot.take);
    for (const std::string& file : slot.then) {
        if (!slot.clip) break;
        ClipImportReport more;
        auto             next = ImportClip(AssetPath(file), sk, s, &more);
        if (!next || !AppendClip(*slot.clip, *next, sk, s, slot.obstacle)) {
            rep.error  = "cannot play " + file + " after it: " + (next ? std::string("not the same layout") : more.error);
            slot.clip  = nullptr;
        }
    }
    slot.report = rep;
    slot.error = slot.clip ? "" : rep.error;
    if (slot.clip) slot.clip->name = slot.take.empty() ? std::filesystem::path(slot.file).stem().string() : slot.take;
    if (slot.clip && cleanHinges_ && hingesMeasured_) CleanHinges(*slot.clip, sk, hinges_);
}

void AnimSet::ParallelFor(size_t n, int threads, const std::function<void(size_t)>& work) {
    std::atomic<size_t> next{0};
    auto                run = [&] {
        for (size_t i; (i = next++) < n;) work(i);
    };
    std::vector<std::thread> pool;
    for (size_t t = 1; t < std::min(n, static_cast<size_t>(std::max(threads, 1))); ++t) pool.emplace_back(run);
    run();
    for (auto& t : pool) t.join();
}

int AnimSet::ImportThreads() {
    if (const char* v = std::getenv("LOCO_ANIM_THREADS"); v && std::atoi(v) > 0) return std::atoi(v);
    return std::max(1, static_cast<int>(std::thread::hardware_concurrency()) - 2);
}

// Every slot imported, on as many threads as there are cores: 430 clips one after another took
// 12 s of every start. Each slot is on its own (its file, its settings, its report), and what the
// importer keeps between them is behind locks (the parsed files, the reference poses of takes).
void AnimSet::ImportAll(const Skeleton& sk) {
    const auto files = [](const AnimSlot& s) {
        std::vector<std::string> out{AssetPath(s.file)};
        for (const std::string& t : s.then) out.push_back(AssetPath(t));
        return out;
    };
    // 1. Every file the clips read, parsed once, the largest first (the last to start is then a
    //    short one). AnimFile keeps them for the clips below.
    std::vector<std::pair<uintmax_t, std::string>> parse;
    {
        std::vector<std::string> all;
        for (const AnimSlot& s : slots_) {
            for (std::string& f : files(s)) all.push_back(std::move(f));
            if (!s.settings.sourceRig.empty()) all.push_back(AssetPath(s.settings.sourceRig));
        }
        std::sort(all.begin(), all.end());
        all.erase(std::unique(all.begin(), all.end()), all.end());
        for (std::string& f : all) {
            std::error_code ec;
            const uintmax_t size = std::filesystem::file_size(f, ec);
            parse.emplace_back(ec ? 0 : size, std::move(f));
        }
        std::sort(parse.begin(), parse.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    }
    const int threads = ImportThreads();
    ParallelFor(parse.size(), threads, [&](size_t i) { AnimFile::Open(parse[i].second); });
    // 2. The clips baked. Slots that read a file in common go one after another, in the set's order,
    //    on one thread: what the importer works out once per take (the reference pose of a take
    //    with no bind pose) is then made by the same slot as when they were all imported in turn.
    std::vector<size_t> group(slots_.size());
    std::iota(group.begin(), group.end(), size_t{0});
    const auto find = [&](size_t i) {
        while (group[i] != i) i = group[i] = group[group[i]];
        return i;
    };
    std::map<std::string, size_t> firstWith;
    for (size_t i = 0; i < slots_.size(); ++i) {
        for (const std::string& f : files(slots_[i])) {
            auto [it, added] = firstWith.emplace(f, i);
            if (!added) group[find(i)] = find(it->second);
        }
    }
    std::map<size_t, std::vector<size_t>> byGroup;
    for (size_t i = 0; i < slots_.size(); ++i) byGroup[find(i)].push_back(i);
    std::vector<std::vector<size_t>> work;
    for (auto& [root, members] : byGroup) work.push_back(std::move(members));
    ParallelFor(work.size(), threads, [&](size_t g) {
        for (size_t i : work[g]) ImportSlot(slots_[i], sk);
    });
}

bool AnimSet::Load(const std::string& jsonPath, const Skeleton& sk, std::string* error) {
    Json j;
    if (!Json::ParseFile(jsonPath, j, error)) return false;
    path_   = jsonPath;
    model_  = j["model"].Str();
    height_ = j["height"].Float(0.0f);
    speeds_.clear();
    for (const auto& gait : j["speeds"].Keys()) speeds_[gait] = j["speeds"][gait].Float(0.0f);
    std::error_code ec;
    stamp_ = std::filesystem::last_write_time(jsonPath, ec);
    slots_.clear();
    cleanHinges_    = j["hinges"].Str() == "clean";
    hingesMeasured_ = false;
    // "include": ["cover.json"]: the clips of other files (beside this one) are added to the set,
    // after its own (a slot this file has already is not taken from them).
    includes_.clear();
    std::vector<std::pair<std::string, Json>> files;
    std::vector<std::string>                  setFiles{jsonPath};  // (what the cache key reads)
    files.emplace_back("", j);
    for (const Json& inc : j["include"].Items()) {
        includes_.push_back(inc.Str());
        const std::string path = (std::filesystem::path(jsonPath).parent_path() / inc.Str()).generic_string();
        Json              more;
        if (!Json::ParseFile(path, more, error)) return false;
        files.emplace_back(inc.Str(), std::move(more));
        setFiles.push_back(path);
    }
    // A set written for a newer build than this one: an option read as missing would play the clip
    // wrong without a word (a strafe left turned the wrong way round), so the set is refused.
    static const char* const kOptions[] = {"file",      "take",      "rate",    "loop",      "hinges", "root",  "rootYaw", "trimStart", "trimEnd",
                                           "speed",     "sourceRig", "reference", "convert", "closeLoop", "floor", "about", "then",    "obstacle", "grade"};
    for (const auto& [from, file] : files) {
        const Json& clips = file["clips"];
        for (const auto& key : clips.Keys()) {
            for (const auto& opt : clips[key].Keys()) {
                if (std::find(std::begin(kOptions), std::end(kOptions), opt) != std::end(kOptions)) continue;
                if (error) *error = jsonPath + ": clip \"" + key + "\" has the option \"" + opt + "\", which this build does not read (build it again)";
                return false;
            }
        }
    }
    for (const auto& [from, file] : files) {
        const Json& clips = file["clips"];
        for (const auto& key : clips.Keys()) {
            if (!from.empty() && std::any_of(slots_.begin(), slots_.end(), [&](const AnimSlot& s) { return s.name == key; })) continue;
            const Json& c = clips[key];
            AnimSlot    s;
            s.from                = from;
            s.name                = key;
            s.file                = c["file"].Str();
            s.take                = c["take"].Str();
            s.rate                = c["rate"].Float(1.0f);
            s.settings.loop       = c["loop"].Bool(true);
            s.hinges              = c["hinges"].Bool(true);
            s.settings.rootMotion = ParseRoot(c["root"].Str("auto"));
            s.settings.rootYaw    = c["rootYaw"].Bool(true);
            s.settings.trimStart  = c["trimStart"].Float(0.0f);
            s.settings.trimEnd    = c["trimEnd"].Float(0.0f);
            s.settings.speedHint  = c["speed"].Float(0.0f);
            s.settings.sourceRig  = c["sourceRig"].Str();
            s.settings.autoReference = c["reference"].Str() == "auto";
            s.settings.positionSpace = s.settings.autoReference || c["convert"].Str() == "position";
            s.settings.closeLoop     = c["closeLoop"].Bool(false);
            s.settings.liftToFloor   = c["floor"].Str() == "lift" ? 1 : c["floor"].Str() == "keep" ? 2 : 0;
            s.settings.turnAbout     = c["about"].Str() == "turn" ? 1 : c["about"].Str() == "keep" ? 0 : -1;
            s.settings.grade         = c["grade"].Bool(false);
            if (c["then"].IsString()) s.then.push_back(c["then"].Str());
            for (const Json& t : c["then"].Items()) s.then.push_back(t.Str());
            s.obstacle = c["obstacle"].Float(0.0f);
            slots_.push_back(std::move(s));
        }
    }
    version_ = NextVersion();
    // The clips: read from the disk cache when nothing they are made of has changed since they
    // were imported, else imported (on every core) and kept there for the next start.
    const uint64_t key = CacheKey(sk, setFiles);
    fromCache_         = ReadCache(key);
    if (fromCache_) return true;
    ImportAll(sk);
    if (cleanHinges_) {
        SE_LOAD_SCOPE("anim: hinges measured and cleaned");
        // The hinge axes are those of the clips made for this skeleton (copied, not converted);
        // every clip is then brought onto them. (Not those marked "hinges": false, read for the
        // ragdoll's axes neither: clips added later do not move the axes the body was tuned on.)
        std::vector<const Clip*> native;
        for (const auto& s : slots_) {
            if (s.clip && !s.report.converted && s.hinges) native.push_back(s.clip.get());
        }
        hinges_         = MeasureHinges(sk, native);
        hingesMeasured_ = true;
        for (auto& s : slots_) {
            if (s.clip) s.report.hingeRoll = CleanHinges(*s.clip, sk, hinges_);
        }
    }
    WriteCache(key);
    return true;
}

bool AnimSet::Save(const std::string& jsonPath) const {
    Json j = Json::Object();
    j.Set("model", Json(model_));
    j.Set("height", Json(static_cast<double>(height_)));
    if (cleanHinges_) j.Set("hinges", Json(std::string("clean")));
    if (!speeds_.empty()) {
        Json speeds = Json::Object();
        for (const auto& [gait, v] : speeds_) speeds.Set(gait, Json(static_cast<double>(v)));
        j.Set("speeds", speeds);
    }
    if (!includes_.empty()) {
        Json inc = Json::Array();
        for (const std::string& f : includes_) inc.Push(Json(f));
        j.Set("include", inc);
    }
    Json clips = Json::Object();
    for (const auto& s : slots_) {
        if (!s.from.empty()) continue;  // (kept in its own file)
        Json c = Json::Object();
        c.Set("file", Json(s.file));
        if (!s.take.empty()) c.Set("take", Json(s.take));
        if (!s.settings.loop) c.Set("loop", Json(false));
        if (!s.hinges) c.Set("hinges", Json(false));
        if (s.settings.liftToFloor) c.Set("floor", Json(std::string(s.settings.liftToFloor == 2 ? "keep" : "lift")));
        if (s.settings.turnAbout >= 0) c.Set("about", Json(std::string(s.settings.turnAbout ? "turn" : "keep")));
        if (!s.then.empty()) {
            Json then = Json::Array();
            for (const std::string& t : s.then) then.Push(Json(t));
            c.Set("then", then);
        }
        if (s.obstacle > 0.0f) c.Set("obstacle", Json(static_cast<double>(s.obstacle)));
        if (s.settings.rootMotion != RootMotionMode::Auto) c.Set("root", Json(std::string(RootName(s.settings.rootMotion))));
        if (!s.settings.rootYaw) c.Set("rootYaw", Json(false));
        if (s.settings.trimStart > 0.0f) c.Set("trimStart", Json(static_cast<double>(s.settings.trimStart)));
        if (s.settings.trimEnd > 0.0f) c.Set("trimEnd", Json(static_cast<double>(s.settings.trimEnd)));
        if (s.settings.speedHint > 0.0f) c.Set("speed", Json(static_cast<double>(s.settings.speedHint)));
        if (!s.settings.sourceRig.empty()) c.Set("sourceRig", Json(s.settings.sourceRig));
        if (s.settings.autoReference) c.Set("reference", Json(std::string("auto")));
        else if (s.settings.positionSpace) c.Set("convert", Json(std::string("position")));
        if (s.settings.closeLoop) c.Set("closeLoop", Json(true));
        if (s.settings.grade) c.Set("grade", Json(true));
        if (s.rate != 1.0f) c.Set("rate", Json(static_cast<double>(s.rate)));
        clips.Set(s.name, std::move(c));
    }
    j.Set("clips", std::move(clips));
    std::ofstream f(jsonPath.empty() ? path_ : jsonPath, std::ios::binary);
    if (!f) return false;
    f << j.Dump(2) << "\n";
    return true;
}

bool AnimSet::ReloadIfChanged(const Skeleton& sk) {
    if (path_.empty()) return false;
    std::error_code ec;
    auto            now = std::filesystem::last_write_time(path_, ec);
    if (ec || now == stamp_) return false;
    return Load(path_, sk);
}

const Clip* AnimSet::Get(const std::string& slot) const {
    for (const auto& s : slots_) {
        if (s.name == slot) return s.clip.get();
    }
    return nullptr;
}

float AnimSet::Rate(const std::string& slot) const {
    for (const auto& s : slots_) {
        if (s.name == slot) return s.rate;
    }
    return 1.0f;
}

bool AnimSet::Assign(const std::string& slot, const std::string& file, const std::string& take, const ClipImportSettings& settings,
                     const Skeleton& sk) {
    AnimSlot* target = nullptr;
    for (auto& s : slots_) {
        if (s.name == slot) target = &s;
    }
    if (!target) {
        slots_.push_back({});
        target       = &slots_.back();
        target->name = slot;
    }
    target->file     = file;
    target->take     = take;
    target->settings = settings;
    Import(*target, sk);
    return target->clip != nullptr;
}

int AnimSet::FailedCount() const {
    int n = 0;
    for (const auto& s : slots_) n += s.clip ? 0 : 1;
    return n;
}

}  // namespace loco
