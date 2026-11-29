#include "app/VideoRecorder.h"

#include <algorithm>
#include <cstdio>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>

#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "mfreadwrite.lib")
#pragma comment(lib, "mfuuid.lib")
#pragma comment(lib, "ole32.lib")

namespace loco {

struct VideoRecorder::Impl {
    IMFSinkWriter*       writer = nullptr;
    DWORD                stream = 0;
    int                  srcW = 0, srcH = 0, w = 0, h = 0, fps = 30;
    bool                 com = false, mf = false;
    std::vector<uint8_t> bgra;
};

namespace {
template <class T>
void Release(T*& p) {
    if (p) p->Release();
    p = nullptr;
}
bool Failed(HRESULT hr, const char* what) {
    if (SUCCEEDED(hr)) return false;
    std::printf("## video: %s failed (0x%08lx)\n", what, static_cast<unsigned long>(hr));
    return true;
}
}  // namespace

VideoRecorder::VideoRecorder() : impl_(std::make_unique<Impl>()) {}
VideoRecorder::~VideoRecorder() { Close(); }
bool VideoRecorder::IsOpen() const { return impl_->writer != nullptr; }

bool VideoRecorder::Open(const std::string& path, int width, int height, int fps, int bitsPerSecond, int outHeight) {
    Close();
    Impl& d = *impl_;
    d.srcW  = width;
    d.srcH  = height;
    d.h     = outHeight > 0 ? outHeight : height;
    d.w     = outHeight > 0 ? static_cast<int>(static_cast<long long>(width) * outHeight / height) : width;
    d.w &= ~1;  // H.264 wants even dimensions
    d.h &= ~1;
    d.fps   = fps;
    frames_ = 0;

    HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    d.com      = SUCCEEDED(hr);  // RPC_E_CHANGED_MODE: somebody else initialised COM; fine, and not ours to undo
    if (Failed(MFStartup(MF_VERSION), "MFStartup")) return false;
    d.mf = true;

    std::wstring  wide(path.begin(), path.end());
    IMFMediaType* out = nullptr;
    IMFMediaType* in  = nullptr;
    bool          ok  = !Failed(MFCreateSinkWriterFromURL(wide.c_str(), nullptr, nullptr, &d.writer), "create sink writer");
    ok = ok && !Failed(MFCreateMediaType(&out), "output type");
    if (ok) {
        out->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
        out->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264);
        out->SetUINT32(MF_MT_AVG_BITRATE, static_cast<UINT32>(bitsPerSecond));
        out->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
        MFSetAttributeSize(out, MF_MT_FRAME_SIZE, static_cast<UINT32>(d.w), static_cast<UINT32>(d.h));
        MFSetAttributeRatio(out, MF_MT_FRAME_RATE, static_cast<UINT32>(fps), 1);
        MFSetAttributeRatio(out, MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
        ok = !Failed(d.writer->AddStream(out, &d.stream), "add stream");
    }
    ok = ok && !Failed(MFCreateMediaType(&in), "input type");
    if (ok) {
        // RGB32 without an explicit stride is bottom-up, which is how the frame buffer is read.
        in->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
        in->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_RGB32);
        in->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
        MFSetAttributeSize(in, MF_MT_FRAME_SIZE, static_cast<UINT32>(d.w), static_cast<UINT32>(d.h));
        MFSetAttributeRatio(in, MF_MT_FRAME_RATE, static_cast<UINT32>(fps), 1);
        MFSetAttributeRatio(in, MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
        ok = !Failed(d.writer->SetInputMediaType(d.stream, in, nullptr), "set input type");
    }
    ok = ok && !Failed(d.writer->BeginWriting(), "begin writing");
    Release(out);
    Release(in);
    if (!ok) {
        Release(d.writer);
        return false;
    }
    d.bgra.resize(static_cast<size_t>(d.w) * d.h * 4);
    return true;
}

bool VideoRecorder::AddFrame(const uint8_t* rgb) {
    Impl& d = *impl_;
    if (!d.writer) return false;
    // To BGRA, scaled if asked (bilinear; the reduction is small).
    const bool same = d.w == d.srcW && d.h == d.srcH;
    for (int y = 0; y < d.h; ++y) {
        uint8_t* o = &d.bgra[static_cast<size_t>(y) * d.w * 4];
        if (same) {
            const uint8_t* p = rgb + static_cast<size_t>(y) * d.srcW * 3;
            for (int x = 0; x < d.w; ++x, p += 3, o += 4) o[0] = p[2], o[1] = p[1], o[2] = p[0], o[3] = 255;
            continue;
        }
        float fy = (static_cast<float>(y) + 0.5f) * static_cast<float>(d.srcH) / static_cast<float>(d.h) - 0.5f;
        int   y0 = std::clamp(static_cast<int>(fy), 0, d.srcH - 1), y1 = std::min(y0 + 1, d.srcH - 1);
        float ty = std::clamp(fy - static_cast<float>(y0), 0.0f, 1.0f);
        for (int x = 0; x < d.w; ++x, o += 4) {
            float fx = (static_cast<float>(x) + 0.5f) * static_cast<float>(d.srcW) / static_cast<float>(d.w) - 0.5f;
            int   x0 = std::clamp(static_cast<int>(fx), 0, d.srcW - 1), x1 = std::min(x0 + 1, d.srcW - 1);
            float tx = std::clamp(fx - static_cast<float>(x0), 0.0f, 1.0f);
            const uint8_t* a = rgb + (static_cast<size_t>(y0) * d.srcW + x0) * 3;
            const uint8_t* b = rgb + (static_cast<size_t>(y0) * d.srcW + x1) * 3;
            const uint8_t* c = rgb + (static_cast<size_t>(y1) * d.srcW + x0) * 3;
            const uint8_t* e = rgb + (static_cast<size_t>(y1) * d.srcW + x1) * 3;
            for (int k = 0; k < 3; ++k) {
                float top = a[k] + (b[k] - a[k]) * tx, bottom = c[k] + (e[k] - c[k]) * tx;
                o[2 - k]  = static_cast<uint8_t>(top + (bottom - top) * ty + 0.5f);
            }
            o[3] = 255;
        }
    }

    const DWORD     bytes  = static_cast<DWORD>(d.bgra.size());
    IMFMediaBuffer* buffer = nullptr;
    IMFSample*      sample = nullptr;
    BYTE*           data   = nullptr;
    bool            ok     = !Failed(MFCreateMemoryBuffer(bytes, &buffer), "create buffer");
    ok = ok && !Failed(buffer->Lock(&data, nullptr, nullptr), "lock buffer");
    if (ok) {
        std::copy(d.bgra.begin(), d.bgra.end(), data);
        buffer->Unlock();
        buffer->SetCurrentLength(bytes);
    }
    ok = ok && !Failed(MFCreateSample(&sample), "create sample");
    if (ok) {
        const LONGLONG unit = 10'000'000LL;  // 100 ns ticks per second
        sample->AddBuffer(buffer);
        sample->SetSampleTime(unit * frames_ / d.fps);
        sample->SetSampleDuration(unit / d.fps);
        ok = !Failed(d.writer->WriteSample(d.stream, sample), "write sample");
    }
    Release(sample);
    Release(buffer);
    if (ok) ++frames_;
    return ok;
}

void VideoRecorder::Close() {
    Impl& d = *impl_;
    if (d.writer) {
        Failed(d.writer->Finalize(), "finalize");
        Release(d.writer);
    }
    if (d.mf) MFShutdown();
    if (d.com) CoUninitialize();
    d.mf = d.com = false;
}

}  // namespace loco

#else  // other platforms: recording is not available

namespace loco {
struct VideoRecorder::Impl {};
VideoRecorder::VideoRecorder() : impl_(std::make_unique<Impl>()) {}
VideoRecorder::~VideoRecorder() = default;
bool VideoRecorder::IsOpen() const { return false; }
bool VideoRecorder::Open(const std::string&, int, int, int, int, int) { return false; }
bool VideoRecorder::AddFrame(const uint8_t*) { return false; }
void VideoRecorder::Close() {}
}  // namespace loco

#endif
