// gyro_cal.h - Gyro zero: is the plane really standing still?
//
// The gyro's zero is what it reads at rest, a few tenths of a degree per
// second to a few degrees on cheap parts. A plane turning slowly and steadily
// (carried, on a turning table, swinging in the wind) reads the same as a
// gyro with a larger zero, and calibrating then puts that turn into every
// later reading: the plane would hold a slow roll or a drifting heading and
// think it level.
//
// So a window of kWindowMs counts as rest only if everything that would show
// a turn says there was none, first half against second half:
//   the gyro       reads the same in both, with little spread
//   the gravity    comes from the same side (any turn but one about the
//                  vertical moves it: 0.05 m/s^2 in 1 s is 0.3 deg/s)
//   the compass    points the same way (a turn about the vertical)
// Without a compass a large zero (kPlain) has to come out the same in two
// windows in a row. In a wind that keeps rocking the plane no window may be
// that quiet: after several failures the limits widen step by step, and the
// zero is taken again and again while the plane waits (refine()).
//
// Pure logic (no Arduino), unit-tested on the PC.
#ifndef FC_GYRO_CAL_H
#define FC_GYRO_CAL_H

#include "fc_math.h"

namespace fc {

class GyroCal {
 public:
  enum Result : uint8_t { BUSY = 0, REST = 1, MOVED = 2 };
  static const uint32_t kWindowMs = 2000;

  void reset() {
    fails_ = 0;
    prevOk_ = false;
    clear();
  }

  // Every IMU sample. heading: compass heading, rad (headingOk). Returns REST
  // or MOVED at the end of each window (MOVED at once for a clear movement);
  // then gyro(), accel() hold the averages of a window at rest.
  Result add(uint32_t nowMs, const float g[3], const float a[3], float heading, bool headingOk, bool imuNew = true) {
    if (!open_) {
      clear();
      open_ = true;
      startMs_ = nowMs;
    }
    const uint32_t t = nowMs - startMs_;
    if (t < kWindowMs) {
      if (!imuNew) return BUSY;
      const float am = sqrtf(sqf(a[0]) + sqf(a[1]) + sqf(a[2]));
      const float gm = sqrtf(sqf(g[0]) + sqf(g[1]) + sqf(g[2]));
      if (gm > kMaxZero + 0.05f * loose() || absf(am - kGravity) > 0.6f) return moved();
      const int h = t < kWindowMs / 2 ? 0 : 1;
      for (int i = 0; i < 3; ++i) {
        // Offsets from the first sample: float sums keep their digits.
        if (n_[0] == 0 && n_[1] == 0) { g0_[i] = g[i]; a0_[i] = a[i]; }
        const float dg = g[i] - g0_[i];
        sg_[h][i] += dg;
        sa_[h][i] += a[i] - a0_[i];
        sq_ += dg * dg;
      }
      ++n_[h];
      if (headingOk) {
        if (nh_[0] == 0 && nh_[1] == 0) h0_ = heading;
        sh_[h] += wrapPi(heading - h0_);
        ++nh_[h];
      }
      return BUSY;
    }
    if (n_[0] < 10 || n_[1] < 10) return moved();
    const float n = static_cast<float>(n_[0]) + n_[1], k = loose();
    float var = sq_ / n, dg = 0.0f, da = 0.0f, mag = 0.0f;
    for (int i = 0; i < 3; ++i) {
      const float m = (sg_[0][i] + sg_[1][i]) / n;
      var -= m * m;
      gyro_[i] = g0_[i] + m;
      accel_[i] = a0_[i] + (sa_[0][i] + sa_[1][i]) / n;
      dg = maxf(dg, absf(sg_[1][i] / n_[1] - sg_[0][i] / n_[0]));
      da = maxf(da, absf(sa_[1][i] / n_[1] - sa_[0][i] / n_[0]));
      mag += sqf(gyro_[i]);
    }
    mag = sqrtf(mag);
    bool ok = dg < 0.004f * k && da < 0.05f * k && sqrtf(maxf(var, 0.0f)) < 0.025f * k && mag < kMaxZero;
    const bool compass = nh_[0] >= 10 && nh_[1] >= 10;
    if (ok && compass) ok = absf(sh_[1] / nh_[1] - sh_[0] / nh_[0]) < 0.02f * k;
    if (!ok) return moved();
    if (!compass && mag > kPlain) {
      bool same = prevOk_;
      for (int i = 0; i < 3; ++i) same = same && absf(gyro_[i] - prev_[i]) < 0.004f * k;
      prevOk_ = true;
      for (int i = 0; i < 3; ++i) prev_[i] = gyro_[i];
      if (!same) {
        open_ = false;
        return BUSY;  // once more
      }
    }
    strict_ = fails_ == 0;
    fails_ = 0;
    prevOk_ = false;
    open_ = false;
    return REST;
  }

  const float* gyro() const { return gyro_; }
  const float* accel() const { return accel_; }
  // The window met the full limits, not the widened ones.
  bool strict() const { return strict_; }

  // While waiting on the ground: the zero follows the gyro as it warms up.
  // Only from a window at full limits and only in small steps. true = changed.
  bool refine(float bias[3]) const {
    if (!strict_) return false;
    for (int i = 0; i < 3; ++i)
      if (absf(gyro_[i] - bias[i]) > 0.02f) return false;
    for (int i = 0; i < 3; ++i) bias[i] += 0.5f * (gyro_[i] - bias[i]);
    return true;
  }

 private:
  static constexpr float kMaxZero = 0.15f;  // rad/s (8.6 deg/s): no part is off by more
  static constexpr float kPlain = 0.035f;   // rad/s (2 deg/s): believed without a second look
  float loose() const { return 1.0f + 0.5f * static_cast<float>(fails_ > 3 ? (fails_ > 13 ? 10 : fails_ - 3) : 0); }
  Result moved() {
    if (fails_ < 255) ++fails_;
    prevOk_ = false;
    open_ = false;
    return MOVED;
  }
  void clear() {
    open_ = false;
    n_[0] = n_[1] = nh_[0] = nh_[1] = 0;
    sq_ = sh_[0] = sh_[1] = 0.0f;
    for (int h = 0; h < 2; ++h)
      for (int i = 0; i < 3; ++i) sg_[h][i] = sa_[h][i] = 0.0f;
  }

  bool open_ = false, prevOk_ = false, strict_ = false;
  uint8_t fails_ = 0;
  uint32_t startMs_ = 0;
  uint16_t n_[2] = {0, 0}, nh_[2] = {0, 0};
  float g0_[3] = {0, 0, 0}, a0_[3] = {0, 0, 0}, h0_ = 0.0f;
  float sg_[2][3] = {{0}}, sa_[2][3] = {{0}}, sq_ = 0.0f, sh_[2] = {0, 0};
  float gyro_[3] = {0, 0, 0}, accel_[3] = {0, 0, 0}, prev_[3] = {0, 0, 0};
};

}  // namespace fc

#endif  // FC_GYRO_CAL_H
