// frames.h - From Basalt's world frame to the link's V frame.
//
// Basalt: world W is gravity-aligned with z UP; the IMU frame i is the
// flight computer's body frame (x forward, y right, z down), because the
// flight computer sends its samples in those axes and the camera-IMU calibration was
// made from the same stream. The link's V frame has z DOWN (like NED):
// V = W turned 180 degrees about x, i.e. (x, -y, -z).
#pragma once
#include <cmath>

namespace vio {

inline void worldToV(const double w[3], float v[3]) {
  v[0] = static_cast<float>(w[0]);
  v[1] = static_cast<float>(-w[1]);
  v[2] = static_cast<float>(-w[2]);
}

// R = rotation of the IMU (body) frame in W (row-major 3x3). The nose is
// the body x axis; its heading in V is atan2(y, x) of R*[1,0,0] in V.
inline float yawInV(const double R[9]) {
  const double nx = R[0], ny = R[3];  // first column
  return static_cast<float>(std::atan2(-ny, nx));
}

}  // namespace vio
