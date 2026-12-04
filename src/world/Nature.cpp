#include "world/Nature.h"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "anim/AnimSet.h"

namespace loco {

namespace {

// The next JSON string from `at` on (its quotes taken off, \" and \\ undone); false at the end.
bool NextString(const std::string& s, size_t& at, std::string& out) {
    const size_t q = s.find('"', at);
    if (q == std::string::npos) return false;
    out.clear();
    size_t i = q + 1;
    for (; i < s.size() && s[i] != '"'; ++i) {
        if (s[i] == '\\' && i + 1 < s.size()) ++i;
        out += s[i];
    }
    at = i + 1;
    return i < s.size();
}

}  // namespace

const Nature& Nature::Get() {
    static const Nature nature = [] {
        Nature n;
        n.Load(AssetPath("nature.json"));
        return n;
    }();
    return nature;
}

bool Nature::Load(const std::string& file) {
    std::ifstream in(file, std::ios::binary);
    if (!in) return false;
    std::stringstream ss;
    ss << in.rdbuf();
    const std::string s = ss.str();
    root_.clear(), roles_.clear();
    // (A flat file: "root": "...", and "roles": { "role": "path", ... }. Nothing else is read.)
    size_t      at = 0;
    std::string key, value;
    bool        inRoles = false;
    while (NextString(s, at, key)) {
        if (key == "roles") {
            inRoles = true;
            continue;
        }
        const size_t colon = s.find_first_not_of(" \t\r\n", at);
        if (colon == std::string::npos || s[colon] != ':') continue;
        const size_t v = s.find_first_not_of(" \t\r\n", colon + 1);
        if (v == std::string::npos || s[v] != '"') continue;
        at = v;
        if (!NextString(s, at, value)) break;
        if (inRoles) roles_.push_back({key, value});
        else if (key == "root") root_ = value;
    }
    if (const char* env = std::getenv("LOCO_NATURE_DIR"); env && *env) root_ = env;
    return true;
}

std::string Nature::Path(const std::string& role) const {
    namespace fs = std::filesystem;
    for (const auto& r : roles_) {
        if (r.first != role) continue;
        fs::path p(r.second);
        if (p.is_relative()) p = fs::path(root_) / p;
        std::error_code ec;
        return fs::exists(p, ec) ? p.generic_string() : std::string();
    }
    return {};
}

std::vector<std::string> Nature::Roles(const std::string& prefix) const {
    std::vector<std::string> out;
    for (const auto& r : roles_)
        if (r.first.compare(0, prefix.size(), prefix) == 0) out.push_back(r.first);
    return out;
}

}  // namespace loco
