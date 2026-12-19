#pragma once
// Height of the main wheels above the ground from a downward rangefinder.
//
// The sensor looks along the body's down axis. In a tilted attitude its
// reading is a slant distance, longer than the true height; and the sensor
// is not at the wheels: on this plane it sits in a ventral hatch at the
// lowest point of the pod, ahead of the main wheels. So the wheels are
// lower or higher than the sensor depending on pitch and roll.
//
//   down  : world "down" in body axes (x forward, y right, z down), unit
//           length (AttitudeEstimator::downInBody()).
//   dx    : how far the sensor is AHEAD of the main-wheel contact points, m.
//   halfTrack : half the distance between the main wheels, m.
//   mount : how far the sensor is ABOVE the wheel contact points, m (its
//           height above the runway with the aircraft level on its wheels).
//
// Yaw does not change the reading: turning about the vertical neither tilts
// the beam nor moves the sensor up or down.
#include <math.h>

#include "fc_math.h"

namespace fc {

// Vertical distance from the sensor down to the lowest main wheel.
inline float rangeWheelDrop(const Vec3& down, float dx, float halfTrack, float mount) {
  // Wheel contact relative to the sensor in body axes: (-dx, +-halfTrack, mount).
  return -down.x * dx + fabsf(down.y) * halfTrack + down.z * mount;
}

// Height of the lowest main wheel above flat ground, m.
inline float rangeToWheelHeight(float slantM, const Vec3& down, float dx, float halfTrack, float mount) {
  return slantM * down.z - rangeWheelDrop(down, dx, halfTrack, mount);
}

}  // namespace fc
