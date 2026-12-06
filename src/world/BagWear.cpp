#include "world/BagWear.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <mutex>

#include "anim/AnimSet.h"
#include "core/Json.h"

namespace loco {

namespace {

const char* const kBoneNames[] = {"hips", "spine", "chest", "neck", "clavicle_l", "clavicle_r", "upperarm_l", "upperarm_r"};

Json Vec(const glm::vec3& v) {
    Json a = Json::Array();
    for (int i = 0; i < 3; ++i) a.Push(Json(static_cast<double>(std::round(v[i] * 10000.0f) / 10000.0f)));
    return a;
}

glm::vec3 VecOf(const Json& j, const glm::vec3& fallback) {
    if (!j.IsArray() || j.Items().size() != 3) return fallback;
    return {j.Items()[0].Float(fallback.x), j.Items()[1].Float(fallback.y), j.Items()[2].Float(fallback.z)};
}

}  // namespace

const char* WearBoneName(WearBone b) {
    const int i = static_cast<int>(b);
    return i >= 0 && i < static_cast<int>(WearBone::Count) ? kBoneNames[i] : "chest";
}

WearBone WearBoneFrom(const std::string& name, WearBone fallback) {
    for (int i = 0; i < static_cast<int>(WearBone::Count); ++i) {
        if (name == kBoneNames[i]) return static_cast<WearBone>(i);
    }
    return fallback;
}

glm::quat BagWear::Turn() const {
    return glm::angleAxis(Radians(turn.z), glm::vec3(0, 0, 1)) * glm::angleAxis(Radians(turn.y), glm::vec3(0, 1, 0)) * glm::angleAxis(Radians(turn.x), glm::vec3(1, 0, 0));
}

void BagWear::SetTurn(const glm::quat& q) {
    // q = Rz * Ry * Rx: back out the three angles.
    const glm::mat3 m = glm::mat3_cast(glm::normalize(q));
    const float     sy = std::clamp(-m[0][2], -1.0f, 1.0f);
    turn.y            = Degrees(std::asin(sy));
    if (std::abs(sy) < 0.9999f) {
        turn.x = Degrees(std::atan2(m[1][2], m[2][2]));
        turn.z = Degrees(std::atan2(m[0][1], m[0][0]));
    } else {
        turn.x = Degrees(std::atan2(-m[2][1], m[1][1]));
        turn.z = 0.0f;
    }
}

namespace BagWears {

std::string Path(const std::string& model) { return AssetPath("props/" + model + ".wear.json"); }

bool Read(const std::string& path, BagWear& out, std::string* error) {
    Json j;
    if (!Json::ParseFile(path, j, error)) return false;
    BagWear w;
    w.bone = WearBoneFrom(j["bone"].Str(), WearBone::Chest);
    w.pos  = VecOf(j["pos"], w.pos);
    w.turn = VecOf(j["turn"], w.turn);
    if (j["ends"].IsArray() && j["ends"].Items().size() == 2) {
        for (int e = 0; e < 2; ++e) w.ends[e] = VecOf(j["ends"].Items()[static_cast<size_t>(e)], w.ends[e]);
    }
    for (const Json& p : j["strap"].Items()) w.strap.push_back({WearBoneFrom(p["bone"].Str(), WearBone::Chest), VecOf(p["pos"], glm::vec3(0.0f)), p["twist"].Float(0.0f)});
    if (j["end_twist"].IsArray() && j["end_twist"].Items().size() == 2) {
        for (int e = 0; e < 2; ++e) w.endTwist[e] = j["end_twist"].Items()[static_cast<size_t>(e)].Float(0.0f);
    }
    w.width     = j["width"].Float(w.width);
    w.thickness = j["thickness"].Float(w.thickness);
    w.follow    = j["follow"].Float(w.follow);
    w.spring    = j["spring"].Float(w.spring);
    w.damping   = j["damping"].Float(w.damping);
    w.collide   = j["collide"].Bool(w.collide);
    out         = w;
    return true;
}

bool Write(const std::string& path, const BagWear& w, std::string* error) {
    Json j = Json::Object();
    j.Set("bone", Json(std::string(WearBoneName(w.bone))));
    j.Set("pos", Vec(w.pos));
    j.Set("turn", Vec(w.turn));
    Json ends = Json::Array();
    for (const glm::vec3& e : w.ends) ends.Push(Vec(e));
    j.Set("ends", ends);
    Json strap = Json::Array();
    for (const WearPoint& p : w.strap) {
        Json q = Json::Object();
        q.Set("bone", Json(std::string(WearBoneName(p.bone))));
        q.Set("pos", Vec(p.pos));
        if (p.twist != 0.0f) q.Set("twist", Json(static_cast<double>(p.twist)));
        strap.Push(q);
    }
    j.Set("strap", strap);
    Json endTwist = Json::Array();
    for (const float t : w.endTwist) endTwist.Push(Json(static_cast<double>(t)));
    j.Set("end_twist", endTwist);
    j.Set("width", Json(static_cast<double>(w.width)));
    j.Set("thickness", Json(static_cast<double>(w.thickness)));
    j.Set("follow", Json(static_cast<double>(w.follow)));
    j.Set("spring", Json(static_cast<double>(w.spring)));
    j.Set("damping", Json(static_cast<double>(w.damping)));
    j.Set("collide", Json(w.collide));
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        if (error) *error = "cannot write " + path;
        return false;
    }
    out << j.Dump(2) << "\n";
    return static_cast<bool>(out);
}

namespace {
std::mutex                    lock;
std::map<std::string, Entry>& Entries() {
    static std::map<std::string, Entry> entries;
    return entries;
}
void ReadInto(const std::string& model, Entry& e) {
    BagWear     w;
    std::string error;
    const std::string path = Path(model);
    if (std::ifstream(path).good()) {
        if (Read(path, w, &error)) {
            e.wear     = w;
            e.has      = true;
            e.fromFile = true;
            e.error.clear();
        } else {
            e.error = error;
        }
    }
    ++e.version;
}
}  // namespace

Entry& Get(const std::string& model) {
    std::lock_guard<std::mutex> hold(lock);
    auto                        it = Entries().find(model);
    if (it == Entries().end()) {
        it = Entries().emplace(model, Entry{}).first;
        ReadInto(model, it->second);
    }
    return it->second;
}

void Reload(const std::string& model) {
    std::lock_guard<std::mutex> hold(lock);
    Entry&                      e = Entries()[model];
    e.has = e.fromFile = false;
    ReadInto(model, e);
}

}  // namespace BagWears

}  // namespace loco
