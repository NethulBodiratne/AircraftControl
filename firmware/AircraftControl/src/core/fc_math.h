// fc_math.h - Small, dependency-free math helpers (works on AVR, ESP32, PC).
#ifndef FC_MATH_H
#define FC_MATH_H

#include <math.h>

namespace fc {

static const float kPi = 3.14159265358979f;
static const float kGravity = 9.80665f;      // m/s^2
static const float kDegToRad = kPi / 180.0f;
static const float kRadToDeg = 180.0f / kPi;
static const float kSeaLevelPa = 101325.0f;
static const float kRhoSeaLevel = 1.225f;    // kg/m^3

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
inline float absf(float v) { return v < 0.0f ? -v : v; }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline float minf(float a, float b) { return a < b ? a : b; }
inline float sqf(float v) { return v * v; }

// Wrap an angle to [-pi, pi).
inline float wrapPi(float a) {
  while (a >= kPi) a -= 2.0f * kPi;
  while (a < -kPi) a += 2.0f * kPi;
  return a;
}

// Move `current` toward `target` by at most `maxStep`.
inline float slew(float current, float target, float maxStep) {
  const float d = target - current;
  if (d > maxStep) return current + maxStep;
  if (d < -maxStep) return current - maxStep;
  return target;
}

// First-order low-pass, alpha derived from cutoff frequency and dt.
inline float lowpassAlpha(float cutoffHz, float dt) {
  if (cutoffHz <= 0.0f) return 1.0f;
  const float rc = 1.0f / (2.0f * kPi * cutoffHz);
  return dt / (rc + dt);
}

// Barometric altitude (m) from pressure relative to a reference pressure
// (ISA troposphere formula).
inline float pressureToAltitude(float pressurePa, float referencePa) {
  if (pressurePa <= 0.0f || referencePa <= 0.0f) return 0.0f;
  return 44330.0f * (1.0f - powf(pressurePa / referencePa, 0.190295f));
}

struct Vec3 {
  float x, y, z;
};

inline float dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Vec3 cross(const Vec3& a, const Vec3& b) {
  Vec3 r = {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
  return r;
}
inline float norm(const Vec3& a) { return sqrtf(dot(a, a)); }

}  // namespace fc

#endif  // FC_MATH_H
