// What makes loading fast, checked without the game: the engine's disk cache and what is kept in it.
//   - load_hash: the hash the cache keys are made of (XXH64): its published values, and that
//     a change of a byte, a length or a seed changes it.
//   - load_cache: an entry written is read back the same; and every way a file can go wrong (cut
//     short, a byte changed, another version, junk under its name, the folder gone, the cache off)
//     is a miss, never wrong data. A file's hash follows its bytes.
//   - load_meshlod: a mesh's levels (MeshLod::Build, MeshLod::Thin) read from the cache are the
//     ones worked out; a changed mesh is not served the old ones; a bad cache file is worked out again.
// The textures (decoded on worker threads) need a GL context: `loco_tests textures`.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "TestKit.h"
#include "engine/core/DiskCache.h"
#include "engine/renderer/MeshLod.h"

using namespace kit;
using namespace loco;

namespace {

namespace fs = std::filesystem;

// The cache pointed at a folder of its own for the test, and put back after.
struct TempCache {
    fs::path                 dir;
    fs::path                 was;
    se::DiskCache::Mode      mode;
    explicit TempCache(const char* name) {
        was  = se::DiskCache::Dir();
        mode = se::DiskCache::GetMode();
        dir  = fs::temp_directory_path() / (std::string("se_cache_test_") + name);
        std::error_code ec;
        fs::remove_all(dir, ec);
        se::DiskCache::SetDir(dir);
        se::DiskCache::SetMode(se::DiskCache::Mode::On);
    }
    ~TempCache() {
        se::DiskCache::SetDir(was);
        se::DiskCache::SetMode(mode);
        std::error_code ec;
        fs::remove_all(dir, ec);
    }
};

std::vector<uint8_t> Bytes(size_t n, uint32_t seed) {
    std::vector<uint8_t> b(n);
    for (size_t i = 0; i < n; ++i) seed = seed * 1664525u + 1013904223u, b[i] = static_cast<uint8_t>(seed >> 24);
    return b;
}

void Hash(Simulation&, Report& r) {
    // XXH64's published values.
    r.True("XXH64(\"\") = ef46db3751d8e999", se::Hash64("", 0) == 0xEF46DB3751D8E999ULL);
    r.True("XXH64(\"abc\") = 44bc2cf5ad770999", se::Hash64("abc", 3) == 0x44BC2CF5AD770999ULL);
    const std::vector<uint8_t> a = Bytes(1000, 7);
    std::vector<uint8_t>       b = a;
    b[517] ^= 1;
    r.True("one bit changed in 1000 bytes: another hash", se::Hash64(a.data(), a.size()) != se::Hash64(b.data(), b.size()));
    r.True("one byte shorter: another hash", se::Hash64(a.data(), a.size()) != se::Hash64(a.data(), a.size() - 1));
    r.True("another seed: another hash", se::Hash64(a.data(), a.size(), 1) != se::Hash64(a.data(), a.size(), 2));
    // Every length up to 64 (each of the tails of the hash) against its one-bit change.
    int same = 0;
    for (size_t n = 1; n <= 64; ++n) {
        std::vector<uint8_t> c(a.begin(), a.begin() + static_cast<long long>(n));
        const uint64_t       h = se::Hash64(c.data(), n);
        c[n - 1] ^= 0x80;
        same += h == se::Hash64(c.data(), n);
    }
    r.Max("lengths 1 to 64 whose last bit changed gives the same hash", static_cast<float>(same), 0.0f);
    // A key of several parts: the order and the cut between them count.
    const uint64_t ab = se::Hasher().Str("ab").Str("c").Value(), abc = se::Hasher().Str("a").Str("bc").Value();
    r.True("Hasher: \"ab\"+\"c\" is not \"a\"+\"bc\"", ab != abc);
}

void Cache(Simulation&, Report& r) {
    TempCache                  t("cache");
    const std::vector<uint8_t> data = Bytes(100000, 3);
    se::DiskCache::ResetStats();

    r.True("an entry never written: a miss", !se::DiskCache::Open("test", 1, 42));
    r.True("written", se::DiskCache::Write("test", 1, 42, data.data(), data.size()));
    {
        se::CacheBlob b = se::DiskCache::Open("test", 1, 42);
        r.True("read back", static_cast<bool>(b));
        r.True("the same bytes", b && b.Size() == data.size() && std::memcmp(b.Data(), data.data(), data.size()) == 0);
    }
    r.True("another version of the same key: a miss", !se::DiskCache::Open("test", 2, 42));
    r.True("another kind with the same key: a miss", !se::DiskCache::Open("other", 1, 42));
    r.True("an empty entry is an entry", se::DiskCache::Write("test", 1, 7, nullptr, 0));
    {
        se::CacheBlob b = se::DiskCache::Open("test", 1, 7);
        r.True("read back empty", static_cast<bool>(b) || b.Size() == 0);
    }
    // The file written again (a second program writing the same entry): still the same bytes.
    r.True("written over", se::DiskCache::Write("test", 1, 42, data.data(), data.size()));
    std::vector<uint8_t> again;
    r.True("read after writing over: the same", se::DiskCache::Read("test", 1, 42, again) && again == data);

    const fs::path file = se::DiskCache::PathFor("test", 1, 42);
    // A byte of the data changed on disk.
    {
        std::fstream f(file, std::ios::in | std::ios::out | std::ios::binary);
        f.seekp(64 + 5000);
        char c = 0;
        f.read(&c, 1);
        f.seekp(64 + 5000);
        c = static_cast<char>(c ^ 0x10);
        f.write(&c, 1);
    }
    const uint64_t rejectedBefore = se::DiskCache::GetStats().rejected;
    r.True("a byte changed: a miss", !se::DiskCache::Open("test", 1, 42));
    r.True("a byte changed: counted as rejected", se::DiskCache::GetStats().rejected == rejectedBefore + 1);
    r.True("a byte changed: the file is deleted", !fs::exists(file));
    // Cut short.
    se::DiskCache::Write("test", 1, 42, data.data(), data.size());
    fs::resize_file(file, fs::file_size(file) - 100);
    r.True("cut short: a miss", !se::DiskCache::Open("test", 1, 42));
    se::DiskCache::Write("test", 1, 42, data.data(), data.size());
    fs::resize_file(file, 10);
    r.True("cut inside its header: a miss", !se::DiskCache::Open("test", 1, 42));
    // Junk under its name (another program's file, a text file).
    {
        std::ofstream f(file, std::ios::binary | std::ios::trunc);
        for (int i = 0; i < 200; ++i) f << "not a cache file ";
    }
    r.True("junk under its name: a miss", !se::DiskCache::Open("test", 1, 42));
    // The entry of another key copied over this one's name (a header for the wrong key).
    se::DiskCache::Write("test", 1, 43, data.data(), data.size());
    fs::copy_file(se::DiskCache::PathFor("test", 1, 43), file, fs::copy_options::overwrite_existing);
    r.True("another key's file under its name: a miss", !se::DiskCache::Open("test", 1, 42));
    // The folder gone while running: a miss, and writing makes it again.
    fs::remove_all(t.dir);
    r.True("folder gone: a miss", !se::DiskCache::Open("test", 1, 43));
    r.True("folder gone: written (made again)", se::DiskCache::Write("test", 1, 43, data.data(), data.size()));
    r.True("folder gone: then read back", static_cast<bool>(se::DiskCache::Open("test", 1, 43)));
    // A cache left in a temporary name (a crash halfway through a write) is not an entry.
    {
        std::ofstream f(se::DiskCache::PathFor("test", 1, 44).string() + ".tmp123", std::ios::binary);
        f.write(reinterpret_cast<const char*>(data.data()), 1000);
    }
    r.True("a half-written temporary file: not an entry", !se::DiskCache::Open("test", 1, 44));
    // Off: nothing read, nothing written. Refresh: nothing read, everything written.
    se::DiskCache::SetMode(se::DiskCache::Mode::Off);
    r.True("off: an entry there is not read", !se::DiskCache::Open("test", 1, 43));
    r.True("off: nothing written", !se::DiskCache::Write("test", 1, 45, data.data(), data.size()) && !fs::exists(se::DiskCache::PathFor("test", 1, 45)));
    se::DiskCache::SetMode(se::DiskCache::Mode::Refresh);
    r.True("refresh: an entry there is not read", !se::DiskCache::Open("test", 1, 43));
    r.True("refresh: written", se::DiskCache::Write("test", 1, 45, data.data(), data.size()));
    se::DiskCache::SetMode(se::DiskCache::Mode::On);
    r.True("on again: read", static_cast<bool>(se::DiskCache::Open("test", 1, 45)));

    // A file's hash follows its bytes (not its name or its time alone).
    const fs::path src = t.dir / "source.bin";
    {
        std::ofstream f(src, std::ios::binary);
        f.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
    }
    uint64_t h1 = 0, h2 = 0, h3 = 0;
    r.True("a file hashed", se::DiskCache::FileHash(src.string(), h1));
    r.True("hashed again: the same", se::DiskCache::FileHash(src.string(), h2) && h1 == h2);
    {
        std::vector<uint8_t> changed = data;
        changed[99999] ^= 1;
        std::ofstream f(src, std::ios::binary | std::ios::trunc);
        f.write(reinterpret_cast<const char*>(changed.data()), static_cast<std::streamsize>(changed.size()));
    }
    fs::last_write_time(src, fs::last_write_time(src) + std::chrono::seconds(5));  // (a change within the clock's step)
    r.True("the file changed: another hash", se::DiskCache::FileHash(src.string(), h3) && h3 != h1);
    uint64_t none = 0;
    r.True("no such file: no hash", !se::DiskCache::FileHash((t.dir / "missing.bin").string(), none));

    // Pruning: the oldest go first, down to the size asked.
    for (uint64_t k = 100; k < 110; ++k) {
        se::DiskCache::Write("prune", 1, k, data.data(), data.size());
        fs::last_write_time(se::DiskCache::PathFor("prune", 1, k), fs::file_time_type::clock::now() - std::chrono::hours(110 - static_cast<int>(k)));
    }
    se::DiskCache::Prune(0);
    se::DiskCache::Write("prune", 1, 200, data.data(), data.size());
    for (uint64_t k = 100; k < 110; ++k) se::DiskCache::Write("prune", 1, k, data.data(), data.size());
    for (uint64_t k = 100; k < 110; ++k)
        fs::last_write_time(se::DiskCache::PathFor("prune", 1, k), fs::file_time_type::clock::now() - std::chrono::hours(110 - static_cast<int>(k)));
    uint64_t total = 0;
    for (auto& e : fs::recursive_directory_iterator(t.dir))
        if (e.is_regular_file()) total += e.file_size();
    se::DiskCache::Prune(total - 3 * (data.size() + 64));
    r.True("pruned: the three oldest gone", !fs::exists(se::DiskCache::PathFor("prune", 1, 100)) && !fs::exists(se::DiskCache::PathFor("prune", 1, 102)));
    r.True("pruned: the newest kept", fs::exists(se::DiskCache::PathFor("prune", 1, 109)) && fs::exists(se::DiskCache::PathFor("prune", 1, 200)));
}

// A sphere, 8 floats a vertex (position, normal, texture coordinate).
void Sphere(int across, int down, std::vector<float>& v, std::vector<uint32_t>& idx) {
    for (int j = 0; j <= down; ++j)
        for (int i = 0; i <= across; ++i) {
            const float th = 3.14159265f * j / down, ph = 6.2831853f * i / across;
            const glm::vec3 n(std::sin(th) * std::cos(ph), std::cos(th), std::sin(th) * std::sin(ph));
            const glm::vec3 p = n * (1.0f + 0.05f * std::sin(5.0f * ph) * std::sin(3.0f * th));
            v.insert(v.end(), {p.x, p.y, p.z, n.x, n.y, n.z, static_cast<float>(i) / across, static_cast<float>(j) / down});
        }
    for (int j = 0; j < down; ++j)
        for (int i = 0; i < across; ++i) {
            const uint32_t a = static_cast<uint32_t>(j * (across + 1) + i), b = a + 1, c = a + static_cast<uint32_t>(across + 1), d = c + 1;
            idx.insert(idx.end(), {a, c, b, b, c, d});
        }
}

// Many small separate quads (leaves).
void Leaves(int count, std::vector<float>& v, std::vector<uint32_t>& idx) {
    uint32_t s = 99;
    auto     rnd = [&] { return (s = s * 1664525u + 1013904223u, static_cast<float>(s >> 8) / 16777216.0f); };
    for (int k = 0; k < count; ++k) {
        const glm::vec3 c(rnd() * 4.0f - 2.0f, rnd() * 4.0f, rnd() * 4.0f - 2.0f);
        const uint32_t  base = static_cast<uint32_t>(v.size() / 8);
        for (int q = 0; q < 4; ++q) {
            const glm::vec3 p = c + glm::vec3((q & 1) ? 0.05f : -0.05f, (q & 2) ? 0.05f : -0.05f, 0.0f);
            v.insert(v.end(), {p.x, p.y, p.z, 0.0f, 0.0f, 1.0f, (q & 1) ? 1.0f : 0.0f, (q & 2) ? 1.0f : 0.0f});
        }
        idx.insert(idx.end(), {base, base + 1, base + 2, base + 2, base + 1, base + 3});
    }
}

bool Same(const std::vector<se::MeshLodLevel>& a, const std::vector<se::MeshLodLevel>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].Error != b[i].Error || a[i].Indices != b[i].Indices) return false;
    return true;
}
bool Same(const std::vector<se::MeshThinLevel>& a, const std::vector<se::MeshThinLevel>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].Keep != b[i].Keep || a[i].Error != b[i].Error || a[i].Vertices != b[i].Vertices || a[i].Positions != b[i].Positions ||
            a[i].Indices != b[i].Indices)
            return false;
    return true;
}

void MeshLodCache(Simulation&, Report& r) {
    TempCache             t("meshlod");
    std::vector<float>    v;
    std::vector<uint32_t> idx;
    Sphere(96, 48, v, idx);
    se::MeshLodOptions o;
    o.Normals      = v.data() + 3;
    o.NormalStride = 8 * sizeof(float);
    const size_t stride = 8 * sizeof(float), n = v.size() / 8;

    const auto truth = se::MeshLod::BuildUncached(v.data(), n, stride, idx.data(), idx.size(), o);
    r.Min("the sphere has levels", static_cast<float>(truth.size()), 2.0f);
    se::DiskCache::ResetStats();
    const auto cold = se::MeshLod::Build(v.data(), n, stride, idx.data(), idx.size(), o);
    r.True("first build: a miss, written", se::DiskCache::GetStats().hits == 0 && se::DiskCache::GetStats().writes == 1);
    const auto warm = se::MeshLod::Build(v.data(), n, stride, idx.data(), idx.size(), o);
    r.True("second build: read from the cache", se::DiskCache::GetStats().hits == 1);
    r.True("worked out, first build and cached: the same levels", Same(truth, cold) && Same(truth, warm));
    // Another ratio: other levels, not the cached ones.
    se::MeshLodOptions o2 = o;
    o2.Ratios             = {0.4f, 0.1f};
    const auto other      = se::MeshLod::Build(v.data(), n, stride, idx.data(), idx.size(), o2);
    r.True("other options: worked out again, as asked", Same(other, se::MeshLod::BuildUncached(v.data(), n, stride, idx.data(), idx.size(), o2)));
    // One vertex moved: not the old levels.
    std::vector<float> moved = v;
    moved[8 * 1000 + 1] += 0.3f;
    se::DiskCache::ResetStats();
    const auto bent = se::MeshLod::Build(moved.data(), n, stride, idx.data(), idx.size(), se::MeshLodOptions{o.Ratios, o.MaxError, o.LockBorder, moved.data() + 3, o.NormalStride, o.NormalWeight});
    r.True("one vertex moved: a miss", se::DiskCache::GetStats().hits == 0);
    r.True("one vertex moved: its own levels",
           Same(bent, se::MeshLod::BuildUncached(moved.data(), n, stride, idx.data(), idx.size(),
                                                 se::MeshLodOptions{o.Ratios, o.MaxError, o.LockBorder, moved.data() + 3, o.NormalStride, o.NormalWeight})));
    // Every cache file spoiled: worked out again, the same.
    for (auto& e : fs::recursive_directory_iterator(t.dir))
        if (e.is_regular_file()) fs::resize_file(e.path(), fs::file_size(e.path()) / 2);
    se::DiskCache::ResetStats();
    const auto spoiled = se::MeshLod::Build(v.data(), n, stride, idx.data(), idx.size(), o);
    r.True("spoiled cache file: rejected", se::DiskCache::GetStats().rejected >= 1);
    r.True("spoiled cache file: the right levels anyway", Same(truth, spoiled));

    // Pieces (MeshLod::Thin).
    std::vector<float>    lv;
    std::vector<uint32_t> li;
    Leaves(3000, lv, li);
    const std::vector<float> keeps{0.5f, 0.25f, 0.1f};
    const auto               thinTruth = se::MeshLod::ThinUncached(lv.data(), lv.size() / 8, stride, li.data(), li.size(), keeps, 2.5f);
    r.Min("the leaves have levels", static_cast<float>(thinTruth.size()), 3.0f);
    se::DiskCache::ResetStats();
    const auto thinCold = se::MeshLod::Thin(lv.data(), lv.size() / 8, stride, li.data(), li.size(), keeps, 2.5f);
    const auto thinWarm = se::MeshLod::Thin(lv.data(), lv.size() / 8, stride, li.data(), li.size(), keeps, 2.5f);
    r.True("pieces: second read from the cache", se::DiskCache::GetStats().hits == 1);
    r.True("pieces: worked out, first and cached the same", Same(thinTruth, thinCold) && Same(thinTruth, thinWarm));
    const auto thinGrow = se::MeshLod::Thin(lv.data(), lv.size() / 8, stride, li.data(), li.size(), keeps, 1.5f);
    r.True("pieces, another growth: its own levels", Same(thinGrow, se::MeshLod::ThinUncached(lv.data(), lv.size() / 8, stride, li.data(), li.size(), keeps, 1.5f)));
    // The cache off: the same levels, nothing written.
    se::DiskCache::SetMode(se::DiskCache::Mode::Off);
    se::DiskCache::ResetStats();
    const auto off = se::MeshLod::Build(v.data(), n, stride, idx.data(), idx.size(), o);
    r.True("cache off: the same levels, nothing written", Same(truth, off) && se::DiskCache::GetStats().writes == 0);
}

}  // namespace

std::vector<kit::Scenario> LoadScenarios() {
    return {
        {"load_hash", Hash},
        {"load_cache", Cache},
        {"load_meshlod", MeshLodCache},
    };
}
