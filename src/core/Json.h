#pragma once
/**
 * Json.h - Minimal JSON reader/writer (objects, arrays, strings, numbers, bools, null).
 * Also accepts // line comments, so config files can be annotated.
 */

#include "engine/core/LoadProfile.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace loco {

class Json {
   public:
    enum class Type { Null, Bool, Number, String, Array, Object };

    Json() = default;
    explicit Json(double v) : type_(Type::Number), num_(v) {}
    explicit Json(bool v) : type_(Type::Bool), bool_(v) {}
    explicit Json(const char* v) : type_(Type::String), str_(v ? v : "") {}
    explicit Json(const std::string& v) : type_(Type::String), str_(v) {}
    static Json Object() {
        Json j;
        j.type_ = Type::Object;
        return j;
    }
    static Json Array() {
        Json j;
        j.type_ = Type::Array;
        return j;
    }

    Type type() const { return type_; }
    bool IsObject() const { return type_ == Type::Object; }
    bool IsArray() const { return type_ == Type::Array; }
    bool IsString() const { return type_ == Type::String; }
    bool IsNumber() const { return type_ == Type::Number; }
    bool IsNull() const { return type_ == Type::Null; }

    bool Has(const std::string& key) const { return type_ == Type::Object && obj_.count(key) > 0; }
    const Json& operator[](const std::string& key) const {
        static const Json null;
        if (type_ != Type::Object) return null;
        auto it = obj_.find(key);
        return it == obj_.end() ? null : it->second;
    }
    Json& Set(const std::string& key, Json v) {
        type_ = Type::Object;
        if (!obj_.count(key)) keys_.push_back(key);
        return obj_[key] = std::move(v);
    }
    void Push(Json v) {
        type_ = Type::Array;
        arr_.push_back(std::move(v));
    }
    const std::vector<Json>&        Items() const { return arr_; }
    const std::vector<std::string>& Keys() const { return keys_; }  // insertion order

    double      Num(double fallback = 0.0) const { return type_ == Type::Number ? num_ : fallback; }
    float       Float(float fallback = 0.0f) const { return type_ == Type::Number ? static_cast<float>(num_) : fallback; }
    int         Int(int fallback = 0) const { return type_ == Type::Number ? static_cast<int>(num_) : fallback; }
    bool        Bool(bool fallback = false) const { return type_ == Type::Bool ? bool_ : fallback; }
    std::string Str(const std::string& fallback = "") const { return type_ == Type::String ? str_ : fallback; }

    static bool Parse(const std::string& text, Json& out, std::string* error = nullptr) {
        Parser p{text, 0, {}};
        out = p.Value();
        p.SkipWs();
        if (p.err.empty() && p.pos != text.size()) p.err = "trailing characters";
        if (!p.err.empty()) {
            if (error) *error = p.err + " at offset " + std::to_string(p.pos);
            return false;
        }
        return true;
    }
    static bool ParseFile(const std::string& path, Json& out, std::string* error = nullptr) {
        SE_LOAD_SCOPE("json: read and parse file");
        std::ifstream f(path, std::ios::binary);
        if (!f) {
            if (error) *error = "cannot open " + path;
            return false;
        }
        std::stringstream ss;
        ss << f.rdbuf();
        return Parse(ss.str(), out, error);
    }

    std::string Dump(int indent = 0) const {
        std::string out;
        Write(out, indent, 0);
        return out;
    }

   private:
    struct Parser {
        const std::string& s;
        size_t             pos;
        std::string        err;

        void SkipWs() {
            for (;;) {
                while (pos < s.size() && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\n' || s[pos] == '\r')) ++pos;
                if (pos + 1 < s.size() && s[pos] == '/' && s[pos + 1] == '/') {
                    while (pos < s.size() && s[pos] != '\n') ++pos;
                    continue;
                }
                break;
            }
        }
        Json Fail(const char* m) {
            if (err.empty()) err = m;
            return {};
        }
        Json Value() {
            SkipWs();
            if (pos >= s.size()) return Fail("unexpected end");
            char c = s[pos];
            if (c == '{') {
                ++pos;
                Json o = Json::Object();
                SkipWs();
                if (pos < s.size() && s[pos] == '}') {
                    ++pos;
                    return o;
                }
                for (;;) {
                    SkipWs();
                    if (pos >= s.size() || s[pos] != '"') return Fail("expected key");
                    std::string k = String();
                    SkipWs();
                    if (pos >= s.size() || s[pos] != ':') return Fail("expected ':'");
                    ++pos;
                    o.Set(k, Value());
                    if (!err.empty()) return {};
                    SkipWs();
                    if (pos < s.size() && s[pos] == ',') {
                        ++pos;
                        SkipWs();
                        if (pos < s.size() && s[pos] == '}') {  // trailing comma
                            ++pos;
                            return o;
                        }
                        continue;
                    }
                    if (pos < s.size() && s[pos] == '}') {
                        ++pos;
                        return o;
                    }
                    return Fail("expected ',' or '}'");
                }
            }
            if (c == '[') {
                ++pos;
                Json a = Json::Array();
                SkipWs();
                if (pos < s.size() && s[pos] == ']') {
                    ++pos;
                    return a;
                }
                for (;;) {
                    a.Push(Value());
                    if (!err.empty()) return {};
                    SkipWs();
                    if (pos < s.size() && s[pos] == ',') {
                        ++pos;
                        SkipWs();
                        if (pos < s.size() && s[pos] == ']') {
                            ++pos;
                            return a;
                        }
                        continue;
                    }
                    if (pos < s.size() && s[pos] == ']') {
                        ++pos;
                        return a;
                    }
                    return Fail("expected ',' or ']'");
                }
            }
            if (c == '"') return Json(String());
            if (s.compare(pos, 4, "true") == 0) {
                pos += 4;
                return Json(true);
            }
            if (s.compare(pos, 5, "false") == 0) {
                pos += 5;
                return Json(false);
            }
            if (s.compare(pos, 4, "null") == 0) {
                pos += 4;
                return {};
            }
            char*  end = nullptr;
            double v   = std::strtod(s.c_str() + pos, &end);
            if (end == s.c_str() + pos) return Fail("unexpected character");
            pos = static_cast<size_t>(end - s.c_str());
            return Json(v);
        }
        std::string String() {
            std::string out;
            ++pos;
            while (pos < s.size() && s[pos] != '"') {
                if (s[pos] == '\\' && pos + 1 < s.size()) {
                    ++pos;
                    char e = s[pos];
                    out += e == 'n' ? '\n' : e == 't' ? '\t' : e;
                } else {
                    out += s[pos];
                }
                ++pos;
            }
            if (pos >= s.size()) err = "unterminated string";
            else ++pos;
            return out;
        }
    };

    void Write(std::string& out, int indent, int depth) const {
        auto nl = [&](int d) {
            if (indent > 0) {
                out += '\n';
                out.append(static_cast<size_t>(indent * d), ' ');
            }
        };
        switch (type_) {
            case Type::Null: out += "null"; break;
            case Type::Bool: out += bool_ ? "true" : "false"; break;
            case Type::Number: {
                char buf[40];
                if (num_ == static_cast<long long>(num_) && std::abs(num_) < 1e15) std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(num_));
                else std::snprintf(buf, sizeof(buf), "%.6g", num_);
                out += buf;
                break;
            }
            case Type::String:
                out += '"';
                for (char c : str_) {
                    if (c == '"' || c == '\\') out += '\\';
                    if (c == '\n') out += "\\n";
                    else out += c;
                }
                out += '"';
                break;
            case Type::Array:
                out += '[';
                for (size_t i = 0; i < arr_.size(); ++i) {
                    if (i) out += ',';
                    nl(depth + 1);
                    arr_[i].Write(out, indent, depth + 1);
                }
                if (!arr_.empty()) nl(depth);
                out += ']';
                break;
            case Type::Object:
                out += '{';
                for (size_t i = 0; i < keys_.size(); ++i) {
                    if (i) out += ',';
                    nl(depth + 1);
                    out += '"' + keys_[i] + "\":";
                    if (indent > 0) out += ' ';
                    obj_.at(keys_[i]).Write(out, indent, depth + 1);
                }
                if (!keys_.empty()) nl(depth);
                out += '}';
                break;
        }
    }

    Type                        type_ = Type::Null;
    double                      num_  = 0.0;
    bool                        bool_ = false;
    std::string                 str_;
    std::vector<Json>           arr_;
    std::map<std::string, Json> obj_;
    std::vector<std::string>    keys_;
};

}  // namespace loco
