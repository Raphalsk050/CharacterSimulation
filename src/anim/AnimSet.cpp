#include "anim/AnimSet.h"

#include <fstream>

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

}  // namespace

std::string AssetPath(const std::string& relative) {
    if (relative.empty()) return relative;
    std::filesystem::path p(relative);
    if (p.is_absolute()) return relative;
    return (std::filesystem::path(LOCO_ASSETS_DIR) / p).generic_string();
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
    ClipImportSettings s = slot.settings;
    if (!s.sourceRig.empty()) s.sourceRig = AssetPath(s.sourceRig);
    ClipImportReport rep;
    slot.clip  = ImportClip(AssetPath(slot.file), sk, s, &rep, slot.take);
    slot.report = rep;
    slot.error = slot.clip ? "" : rep.error;
    if (slot.clip) slot.clip->name = slot.take.empty() ? std::filesystem::path(slot.file).stem().string() : slot.take;
    if (slot.clip && cleanHinges_ && hingesMeasured_) CleanHinges(*slot.clip, sk, hinges_);
    ++version_;
}

bool AnimSet::Load(const std::string& jsonPath, const Skeleton& sk, std::string* error) {
    Json j;
    if (!Json::ParseFile(jsonPath, j, error)) return false;
    path_   = jsonPath;
    model_  = j["model"].Str();
    height_ = j["height"].Float(0.0f);
    std::error_code ec;
    stamp_ = std::filesystem::last_write_time(jsonPath, ec);
    slots_.clear();
    cleanHinges_    = j["hinges"].Str() == "clean";
    hingesMeasured_ = false;
    const Json& clips = j["clips"];
    for (const auto& key : clips.Keys()) {
        const Json& c = clips[key];
        AnimSlot    s;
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
        Import(s, sk);
        slots_.push_back(std::move(s));
    }
    if (cleanHinges_) {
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
    return true;
}

bool AnimSet::Save(const std::string& jsonPath) const {
    Json j = Json::Object();
    j.Set("model", Json(model_));
    j.Set("height", Json(static_cast<double>(height_)));
    if (cleanHinges_) j.Set("hinges", Json(std::string("clean")));
    Json clips = Json::Object();
    for (const auto& s : slots_) {
        Json c = Json::Object();
        c.Set("file", Json(s.file));
        if (!s.take.empty()) c.Set("take", Json(s.take));
        if (!s.settings.loop) c.Set("loop", Json(false));
        if (!s.hinges) c.Set("hinges", Json(false));
        if (s.settings.rootMotion != RootMotionMode::Auto) c.Set("root", Json(std::string(RootName(s.settings.rootMotion))));
        if (!s.settings.rootYaw) c.Set("rootYaw", Json(false));
        if (s.settings.trimStart > 0.0f) c.Set("trimStart", Json(static_cast<double>(s.settings.trimStart)));
        if (s.settings.trimEnd > 0.0f) c.Set("trimEnd", Json(static_cast<double>(s.settings.trimEnd)));
        if (s.settings.speedHint > 0.0f) c.Set("speed", Json(static_cast<double>(s.settings.speedHint)));
        if (!s.settings.sourceRig.empty()) c.Set("sourceRig", Json(s.settings.sourceRig));
        if (s.settings.autoReference) c.Set("reference", Json(std::string("auto")));
        else if (s.settings.positionSpace) c.Set("convert", Json(std::string("position")));
        if (s.settings.closeLoop) c.Set("closeLoop", Json(true));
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
