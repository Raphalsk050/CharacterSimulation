#pragma once
/**
 * VideoRecorder - Writes frames to an H.264 .mp4 with the encoder that ships with Windows (Media
 * Foundation), so recording a run needs no external tool. Frames come straight from the frame
 * buffer; the caller advances the simulation by exactly one frame time per frame, which makes
 * the video play at the right speed however long a frame took to render and encode.
 */

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace loco {

class VideoRecorder {
   public:
    VideoRecorder();
    ~VideoRecorder();

    // `outHeight` > 0 scales the frames to that height (width follows the aspect ratio).
    bool Open(const std::string& path, int width, int height, int fps, int bitsPerSecond, int outHeight = 0);
    // `rgb`: width * height * 3 bytes, bottom row first (what glReadPixels returns).
    bool AddFrame(const uint8_t* rgb);
    void Close();
    bool IsOpen() const;
    int  Frames() const { return frames_; }

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    int                   frames_ = 0;
};

}  // namespace loco
