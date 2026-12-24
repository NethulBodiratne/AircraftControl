// encoder.h - Flight video through the Pi's hardware encoders (V4L2
// memory-to-memory devices): H.264 on /dev/video11, JPEG on /dev/video31.
// The CPU only copies each frame into the encoder's buffer (or passes the
// camera's own buffer); the encoding is done by the VideoCore.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace vio {

enum class VideoCodec { H264, JPEG };

class H264Encoder {
 public:
  ~H264Encoder() { close(); }
  // dmabuf = true: frames are passed as the camera's own buffers (no copy).
  // JPEG: kbps is ignored and jpegQuality (1-100) sets the size.
  bool open(int width, int height, int stride, size_t frameBytes, int fps, int kbps, bool dmabuf, std::string* err,
            VideoCodec codec = VideoCodec::H264, int jpegQuality = 60, int keyIntervalFrames = 0);
  VideoCodec codec() const { return codec_; }
  // Camera buffers still with the encoder are handed to release (if given).
  void close(const std::function<void(void*)>& release = nullptr);
  bool isOpen() const { return fd_ >= 0; }
  int fd() const { return fd_; }
  // Copies one YUV420 frame in; false if no input buffer is free (frame dropped).
  bool encode(const uint8_t* yuv, size_t n, int64_t tNs);
  // Zero copy: hands the camera buffer itself to the encoder. token comes
  // back through reclaim() once the encoder has read the frame. False if
  // every input slot is busy (the caller keeps the buffer).
  bool encodeDmabuf(int fd, size_t bytes, size_t bufLen, int64_t tNs, void* token);
  // Returns finished input buffers (their tokens) to the caller.
  void reclaim(const std::function<void(void*)>& release);
  bool dmabuf() const { return dmabuf_; }
  // Hands every finished piece of the H.264 stream to sink.
  void drain(const std::function<void(const uint8_t*, size_t)>& sink);

 // Camera exposure (the tNs given in) to compressed picture, the longest
  // since the last call, ns.
  int64_t slowestNs() { const int64_t v = slowNs_; slowNs_ = 0; return v; }

 private:
  int64_t slowNs_ = 0;
  struct Buf { void* p; size_t len; bool free; void* token; };
  int fd_ = -1;
  std::vector<Buf> in_, out_;
  size_t frameBytes_ = 0;
  bool dmabuf_ = false;
  VideoCodec codec_ = VideoCodec::H264;
};

}  // namespace vio
