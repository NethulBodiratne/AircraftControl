// orient.h - mount a sensor in any right-angle orientation.
//
// A sensor board does not have to lie flat: stand it on edge, flip it, turn
// it - then say where its axes point. Each board_config entry lists, for the
// aircraft's forward, right and down axes, which chip axis lies along it:
//   1 = chip +X, 2 = chip +Y, 3 = chip +Z, negative = the opposite way.
// Examples (aircraft FRD = forward, right, down):
//   flat, chip X to the nose, chip Z up ............ { 1, -2, -3 }
//   flat, chip X to the tail, chip Z up ............ {-1,  2, -3 }
//   on edge against the left wall, X forward, Z right { 1,  3,  2 }
// Use the same rule for gyro, accelerometer and magnetometer axes.
#ifndef HAL_ORIENT_H
#define HAL_ORIENT_H

#include <stdint.h>

namespace hal {

struct AxisMap { int8_t a[3]; };

inline void applyAxisMap(const AxisMap& m, const float chip[3], float body[3]) {
  for (int i = 0; i < 3; ++i) {
    const int8_t k = m.a[i];
    const int idx = (k < 0 ? -k : k) - 1;
    body[i] = (idx >= 0 && idx < 3) ? (k < 0 ? -chip[idx] : chip[idx]) : 0.0f;
  }
}

}  // namespace hal

#endif  // HAL_ORIENT_H
