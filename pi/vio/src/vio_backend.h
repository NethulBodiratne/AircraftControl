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
  double bg[3] = {0, 0, 0}, ba[3] = {0, 0, 0};  // IMU biases left after the calibration, that IMU's axes
};

// What is known about the motion at the moment the estimator starts. Without
// it (warm = false) it starts from zero speed and the direction of one
// accelerometer reading: right for a plane standing still, wrong in the air,
// where it could not find its speed and scale by itself in straight flight.
struct VioStart {
  bool warm = false;
  int64_t tNs = 0;                 // time of the state; IMU samples after it follow
  double pos[3] = {0, 0, 0};       // world z up, main IMU's axes for R
  double vel[3] = {0, 0, 0};
  double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  double bg[3] = {0, 0, 0}, ba[3] = {0, 0, 0};  // as in VioResult
  double velSd = 0, tiltSd = 0;    // m/s, rad; 0 = not known
  double bgSd = 0.1, baSd = 0.05;  // rad/s, m/s^2 (what a calibrated accelerometer is off by)
};

class VioBackend {
 public:
  virtual ~VioBackend() {}
  virtual const char* name() const = 0;
  // quality 0 = light, 1 = medium; imuId 0 = main IMU, 1 = backup (which has
  // a calibration of its own). Returns false (with err) if it cannot run.
  // From here on pictures are tracked; begin() starts the estimator.
  virtual bool start(int quality, int imuId, std::string* err) = 0;
  virtual void begin(const VioStart& s) = 0;
  virtual bool begun() const = 0;
  virtual void stop() = 0;
  virtual bool running() const = 0;
  // The IMU given to start(), as read. Only after begin().
  virtual void imu(int64_t tNs, const float gyro[3], const float accel[3]) = 0;
  // A reading as the calibration corrects it, in the main IMU's axes
  // (turn = false: left in its own). Without a calibration: unchanged.
  virtual void corrected(int imuId, const float gyro[3], const float accel[3], bool turn, double g[3], double a[3]) const {
    (void)imuId; (void)turn;
    for (int i = 0; i < 3; ++i) { g[i] = static_cast<double>(gyro[i]); a[i] = static_cast<double>(accel[i]); }
  }
  // A vector in the axes of the given IMU, turned into the main one's.
  virtual void toMain(int imuId, double v[3]) const { (void)imuId; (void)v; }
  // IMU clock minus camera time stamps (from the calibration): added to a
  // picture's time before it is used.
  virtual int64_t cameraOffsetNs() const { return 0; }
  // Height above the ground from another sensor, with its 1-sigma (m); sd 0 =
  // not known. Optional: it only steadies the scale.
  virtual void height(double h, double sd) { (void)h; (void)sd; }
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
