// camera.h - Camera Module 3 through libcamera: a small greyscale stream
// for VIO and (optionally) a larger one for the flight video, from one
// sensor read-out. The ISP does the scaling, so the CPU only sees the
// 376 x 240 image. Focus is locked (the calibration depends on it) and the
// exposure is set by the program (exposure.h), not by the camera's AE.
//
// Built only with libcamera (-DWITH_LIBCAMERA=ON, the default on the Pi).
#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "config.h"

namespace vio {

struct CameraFrame {
  int64_t tNs;            // middle of the exposure of the middle row, Pi monotonic clock
  int exposureUs;
  const uint8_t* grey;    // VIO image (Y plane)
  int width, height, stride;
  const uint8_t* video;   // video image (YUV420, contiguous planes) or null
  size_t videoBytes;
  int videoStride;
  int videoFd;            // dmabuf of the video image (for the encoder, zero copy)
  size_t videoBufLen;     // whole dmabuf length
  void* token;            // pass to Camera::release() if the frame was held
};

class Camera {
 public:
  Camera();
  ~Camera();
  bool open(const Config& cfg, std::string* err);
  void close();
  bool start(std::string* err);
  void stop();
  bool running() const;
  // A file descriptor that becomes readable when a frame is waiting.
  int eventFd() const;
  // Processes waiting frames: calls fn for each, then gives the buffers
  // back to the camera, unless fn returns true: then the frame is held
  // (its video buffer is with the encoder) until release(token).
  void dispatch(const std::function<bool(const CameraFrame&)>& fn);
  void release(void* token);
  // Applied from the next frame on.
  void setExposure(int us, float gain);
  void setFrameRate(int fps);

 private:
  struct Impl;
  std::unique_ptr<Impl> d_;
};

}  // namespace vio
