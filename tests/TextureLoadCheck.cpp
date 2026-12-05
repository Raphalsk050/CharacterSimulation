// loco_tests textures: the engine's texture loading (se::Texture) on a GL context of its own, in a
// window that is never shown. Pictures are decoded on the engine's workers and sent to the GPU at
// their first use or at Texture::FinishLoads: what the GPU ends up holding must be the picture
// either way, and a file that is missing, not a picture or cut short must give no texture and no
// wait. SE_TEXTURE_ASYNC=0 runs the same checks on the old way (each file read when created).
#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "engine/Log.h"
#include "engine/renderer/Texture.h"

namespace fs = std::filesystem;

namespace {

int g_passed = 0, g_failed = 0;

void Check(bool ok, const std::string& what) {
    std::printf("##   %s %s\n", ok ? "ok" : "FAIL", what.c_str());
    ok ? ++g_passed : ++g_failed;
}

// A picture: `channels` bytes a pixel (1 grey, 3 RGB, 4 RGBA), rows from the bottom one up (as a
// texture holds them).
struct Picture {
    int                  w = 0, h = 0, channels = 0;
    std::vector<uint8_t> px;
    uint8_t              At(int x, int y, int c) const { return px[(static_cast<size_t>(y) * w + x) * channels + c]; }
};

Picture Make(int w, int h, int channels, int seed) {
    Picture p{w, h, channels, std::vector<uint8_t>(static_cast<size_t>(w) * h * channels)};
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            for (int c = 0; c < channels; ++c) p.px[(static_cast<size_t>(y) * w + x) * channels + c] = static_cast<uint8_t>((x * 37 + y * 91 + c * 53 + seed * 17) & 0xFF);
    return p;
}

// An uncompressed TGA, bottom row first.
void WriteTga(const fs::path& file, const Picture& p) {
    std::vector<uint8_t> bytes(18, 0);
    bytes[2]  = p.channels == 1 ? 3 : 2;
    bytes[12] = static_cast<uint8_t>(p.w & 0xFF), bytes[13] = static_cast<uint8_t>(p.w >> 8);
    bytes[14] = static_cast<uint8_t>(p.h & 0xFF), bytes[15] = static_cast<uint8_t>(p.h >> 8);
    bytes[16] = static_cast<uint8_t>(p.channels * 8);
    bytes[17] = p.channels == 4 ? 8 : 0;  // alpha bits; the origin at the bottom left
    for (int y = 0; y < p.h; ++y)
        for (int x = 0; x < p.w; ++x) {
            if (p.channels == 1) {
                bytes.push_back(p.At(x, y, 0));
                continue;
            }
            bytes.push_back(p.At(x, y, 2)), bytes.push_back(p.At(x, y, 1)), bytes.push_back(p.At(x, y, 0));
            if (p.channels == 4) bytes.push_back(p.At(x, y, 3));
        }
    std::ofstream(file, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}

// A PNG of `w` x `h` RGB with its header alone: what tells its size is there (a header read
// says it is a picture), its pixels are not (decoding it fails). stb_image fills a TGA cut short
// with zeros instead, so that is no test of a failed decode.
void WritePngHeaderOnly(const fs::path& file, int w, int h) {
    const uint8_t bytes[] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A,  // signature
                             0, 0, 0, 13, 'I', 'H', 'D', 'R',                // the header chunk
                             static_cast<uint8_t>(w >> 24), static_cast<uint8_t>(w >> 16), static_cast<uint8_t>(w >> 8), static_cast<uint8_t>(w),
                             static_cast<uint8_t>(h >> 24), static_cast<uint8_t>(h >> 16), static_cast<uint8_t>(h >> 8), static_cast<uint8_t>(h),
                             8, 2, 0, 0, 0,  // 8 bits, RGB, deflate, no filter, not interlaced
                             0, 0, 0, 0};    // (its CRC: stb_image does not check it)
    std::ofstream(file, std::ios::binary).write(reinterpret_cast<const char*>(bytes), sizeof bytes);
}

// What the GPU holds at a mip level, RGBA (a grey picture reads back as red; no alpha as 255).
std::vector<uint8_t> ReadBack(uint32_t id, int level, int& w, int& h) {
    GLint bound = 0;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &bound);
    glBindTexture(GL_TEXTURE_2D, id);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, level, GL_TEXTURE_WIDTH, &w);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, level, GL_TEXTURE_HEIGHT, &h);
    std::vector<uint8_t> out(static_cast<size_t>(std::max(w, 0)) * std::max(h, 0) * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    if (!out.empty()) glGetTexImage(GL_TEXTURE_2D, level, GL_RGBA, GL_UNSIGNED_BYTE, out.data());
    glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(bound));
    return out;
}

// Whether the GPU holds exactly the picture.
bool Holds(const se::Texture& t, const Picture& p) {
    int        w = 0, h = 0;
    const auto got = ReadBack(t.GetId(), 0, w, h);
    if (w != p.w || h != p.h) return false;
    for (int y = 0; y < p.h; ++y)
        for (int x = 0; x < p.w; ++x) {
            const uint8_t* g = &got[(static_cast<size_t>(y) * w + x) * 4];
            const uint8_t  want[4] = {p.At(x, y, 0), p.channels >= 3 ? p.At(x, y, 1) : uint8_t(0), p.channels >= 3 ? p.At(x, y, 2) : uint8_t(0),
                                      p.channels == 4 ? p.At(x, y, 3) : uint8_t(255)};
            for (int c = 0; c < 4; ++c)
                if (g[c] != want[c]) return false;
        }
    return true;
}

double Seconds(std::chrono::steady_clock::time_point since) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
}

}  // namespace

int RunTextureCheck(int /*argc*/, char** /*argv*/) {
    se::LogInit(false);  // (a texture that cannot be read is logged)
    if (!glfwInit()) {
        std::printf("## textures: no GLFW\n");
        return 1;
    }
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_FOCUS_ON_SHOW, GLFW_FALSE);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow* window = glfwCreateWindow(64, 64, "loco_tests textures", nullptr, nullptr);
    if (!window) {
        std::printf("## textures: no GL context\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress));
    const char* mode = std::getenv("SE_TEXTURE_ASYNC");
    const bool  async = !(mode && mode[0] == '0');
    std::printf("## textures: %s\n", async ? "decoded on the workers" : "read when created (SE_TEXTURE_ASYNC=0)");

    const fs::path dir = fs::temp_directory_path() / ("loco_textures_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir);
    {
        // --- Plain pictures: RGB of an odd width (rows not a multiple of 4 bytes), grey, RGBA.
        std::printf("## --- textures_plain\n");
        const Picture rgb = Make(5, 3, 3, 1), grey = Make(4, 4, 1, 2), rgba = Make(3, 2, 4, 3);
        WriteTga(dir / "rgb.tga", rgb), WriteTga(dir / "grey.tga", grey), WriteTga(dir / "rgba.tga", rgba);
        auto a = se::Texture::Create((dir / "rgb.tga").string());
        Check(a != nullptr, "RGB: a texture");
        if (a) {
            Check(a->GetWidth() == 5 && a->GetHeight() == 3 && a->GetChannels() == 3, "RGB: its size known at once (5x3, 3 channels)");
            Check(a->IsPending() == async, async ? "RGB: left to the workers" : "RGB: sent when created");
            Check(Holds(*a, rgb), "RGB: the GPU holds the picture");
            Check(!a->IsPending(), "RGB: nothing pending after its first use");
        }
        auto b = se::Texture::Create((dir / "grey.tga").string());
        Check(b && b->GetChannels() == 1 && Holds(*b, grey), "grey: the GPU holds the picture");
        auto c = se::Texture::Create((dir / "rgba.tga").string());
        Check(c && c->GetChannels() == 4 && Holds(*c, rgba), "RGBA: the GPU holds the picture");
    }
    {
        // --- Many at once, sent by FinishLoads; dropped before being sent; moved while pending.
        std::printf("## --- textures_many\n");
        std::vector<Picture>                      pics;
        std::vector<std::shared_ptr<se::Texture>> made;
        for (int i = 0; i < 40; ++i) {
            pics.push_back(Make(16 + i, 9 + i % 5, i % 2 ? 4 : 3, 10 + i));
            WriteTga(dir / ("many" + std::to_string(i) + ".tga"), pics.back());
        }
        const int before = se::Texture::PendingLoads();
        for (int i = 0; i < 40; ++i) made.push_back(se::Texture::Create((dir / ("many" + std::to_string(i) + ".tga")).string()));
        Check(se::Texture::PendingLoads() - before == (async ? 40 : 0), "40 created: as many pending as decoded on the workers");
        const int sent = se::Texture::FinishLoads();
        Check(sent == (async ? 40 : 0), "FinishLoads sends them all");
        Check(se::Texture::PendingLoads() == 0, "none pending after FinishLoads");
        bool all = true;
        for (int i = 0; i < 40; ++i) all = all && made[i] && !made[i]->IsPending() && Holds(*made[i], pics[i]);
        Check(all, "every one of the 40 is its own picture");

        std::vector<std::shared_ptr<se::Texture>> dropped;
        for (int i = 0; i < 8; ++i) dropped.push_back(se::Texture::Create((dir / ("many" + std::to_string(i) + ".tga")).string()));
        dropped.clear();
        Check(se::Texture::PendingLoads() == 0, "dropped before being sent: no longer pending");
        Check(se::Texture::FinishLoads() == 0, "dropped: FinishLoads has nothing to send");

        se::Texture first((dir / "many3.tga").string());
        se::Texture second(std::move(first));
        Check(first.GetId() == 0 && !first.IsValid(), "moved from while pending: empty");
        Check(Holds(second, pics[3]), "moved to while pending: the picture");
        Check(se::Texture::PendingLoads() == 0, "moved: nothing left pending");
    }
    {
        // --- Sent in the middle of drawing: the texture bound before stays bound.
        std::printf("## --- textures_binding\n");
        GLuint other = 0;
        glGenTextures(1, &other);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, other);
        auto  late = se::Texture::Create((dir / "many5.tga").string());
        const uint32_t id = late ? late->GetId() : 0;
        GLint bound = 0;
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &bound);
        Check(id != 0, "sent at its first use");
        Check(static_cast<GLuint>(bound) == other, "the texture bound before is still bound");
        glBindTexture(GL_TEXTURE_2D, 0);
        glDeleteTextures(1, &other);
    }
    {
        // --- What cannot be read: no texture, and nothing waited for.
        std::printf("## --- textures_unreadable\n");
        Check(se::Texture::Create((dir / "no_such.tga").string()) == nullptr, "missing file: no texture");
        std::ofstream(dir / "words.tga") << "not a picture at all, only words";
        Check(se::Texture::Create((dir / "words.tga").string()) == nullptr, "a file of words: no texture");
        WritePngHeaderOnly(dir / "short.png", 64, 64);
        const auto started = std::chrono::steady_clock::now();
        auto       cut     = se::Texture::Create((dir / "short.png").string());
        const bool none    = !cut || cut->GetId() == 0;
        Check(none, "cut short: no texture on the GPU");
        Check(!cut || !cut->IsValid(), "cut short: not valid once tried");
        Check(Seconds(started) < 2.0, "cut short: no wait");
        Check(se::Texture::PendingLoads() == 0, "cut short: nothing left pending");
    }
    {
        // --- Cut-outs from two files: the same levels as from the same pixels in memory.
        std::printf("## --- textures_cutout\n");
        const int w = 32, h = 32;
        Picture   colour = Make(w, h, 3, 4), alpha{w, h, 1, std::vector<uint8_t>(static_cast<size_t>(w) * h)};
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                const float dx = static_cast<float>(x) - 15.5f, dy = static_cast<float>(y) - 15.5f;
                alpha.px[static_cast<size_t>(y) * w + x] = dx * dx + dy * dy < 100.0f ? 255 : 0;  // a disc
            }
        WriteTga(dir / "leaf.tga", colour), WriteTga(dir / "leaf_alpha.tga", alpha);
        auto fromFiles = se::Texture::CreateCutout((dir / "leaf.tga").string(), (dir / "leaf_alpha.tga").string(), 0.5f);
        auto again     = se::Texture::CreateCutout((dir / "leaf.tga").string(), (dir / "leaf_alpha.tga").string(), 0.5f);
        Check(fromFiles != nullptr, "cut-out: a texture");
        Check(fromFiles == again, "cut-out asked for twice: the same one");
        std::vector<uint8_t> rgba(static_cast<size_t>(w) * h * 4);
        for (int i = 0; i < w * h; ++i) {
            rgba[i * 4] = colour.px[i * 3], rgba[i * 4 + 1] = colour.px[i * 3 + 1], rgba[i * 4 + 2] = colour.px[i * 3 + 2];
            rgba[i * 4 + 3] = alpha.px[i];
        }
        auto fromPixels = se::Texture::CreateCutoutFromPixels(rgba, w, h, 0.5f, "leaf in memory");
        bool same = fromFiles && fromPixels;
        int  levels = 0;
        for (int level = 0; same; ++level) {
            int        aw = 0, ah = 0, bw = 0, bh = 0;
            const auto a = ReadBack(fromFiles->GetId(), level, aw, ah);
            const auto b = ReadBack(fromPixels->GetId(), level, bw, bh);
            if (aw == 0 && bw == 0) break;
            same = aw == bw && ah == bh && a == b;
            ++levels;
        }
        Check(same && levels >= 6, "cut-out from files: every level as from the same pixels (" + std::to_string(levels) + " levels)");
        Check(se::Texture::CreateCutout((dir / "leaf.tga").string(), (dir / "no_such.tga").string(), 0.5f) == nullptr, "cut-out without its alpha file: none");
        WritePngHeaderOnly(dir / "leaf_short.png", w, h);
        auto cutShort = se::Texture::CreateCutout((dir / "leaf_short.png").string(), (dir / "leaf_alpha.tga").string(), 0.5f);
        Check(!cutShort || cutShort->GetId() == 0, "cut-out whose colour file is cut short: none on the GPU");
    }
    se::Texture::FinishLoads();
    std::error_code ec;
    fs::remove_all(dir, ec);
    Check(!fs::exists(dir), "the test's files removed");
    std::printf("## ==== textures: %d checks passed, %d failed\n", g_passed, g_failed);
    glfwDestroyWindow(window);
    glfwTerminate();
    return g_failed == 0 ? 0 : 1;
}
