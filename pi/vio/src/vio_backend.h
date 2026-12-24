// vio_backend.h - The VIO engine behind a small interface, so the program
// runs (recording only) without Basalt, and Basalt can be swapped for
// another library later.
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "config.h"

namespace vio {

struct VioResult {
  int64_t tNs = 0;         // frame time, Pi clock
  double pos[3] = {0, 0, 0};  // Basalt world frame (z up)
  double vel[3] = {0, 0, 0};
  double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // body (IMU) orientation in world, row-major
  int features = 0;
};

class VioBackend {
 public:
  virtual ~VioBackend() {}
  virtual const char* name() const = 0;
  // quality 0 = light, 1 = medium. Returns false (with err) if it cannot run.
  virtual bool start(int quality, std::string* err) = 0;
  virtual void stop() = 0;
  virtual bool running() const = 0;
  virtual void imu(int64_t tNs, const float gyro[3], const float accel[3]) = 0;
  // 8-bit greyscale; the backend copies what it needs.
  virtual void frame(int64_t tNs, const uint8_t* img, int w, int h, int stride) = 0;
  // Next result, if any (non-blocking).
  virtual bool poll(VioResult* r) = 0;
  // A file descriptor that becomes readable when a result is waiting, so the
  // main loop sleeps instead of polling; -1 if the backend has none.
  virtual int resultFd() const { return -1; }
  // The direction each pixel of a w x h picture looks in (w*h unit vectors,
  // body axes) and where the camera sits from the IMU, from the calibration.
  // After start(). false: not known.
  virtual bool cameraRays(int w, int h, std::vector<float>* dir, float arm[3]) const {
    (void)w; (void)h; (void)dir; (void)arm;
    return false;
  }
  // Features tracked in the latest frame (from the optical flow).
  virtual int lastFeatures() const = 0;
};

std::unique_ptr<VioBackend> makeBackend(const Config& cfg);

}  // namespace vio
