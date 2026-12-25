// attitude_estimator.h - Mahony complementary filter (gyro + accelerometer).
//
// The gyro is integrated for fast, smooth attitude; the accelerometer's
// gravity direction slowly pulls roll/pitch back to remove drift. For a
// fixed-wing aircraft the accelerometer also sees centripetal acceleration
// in turns, so when airspeed is known we subtract it (V*r, -V*q) and we
// trust the accelerometer less whenever |accel| is far from 1 g. Speeding up
// or braking looks like a pitch angle as well (2 m/s2 = 12 deg): the change of
// the airspeed is subtracted too, where it is measured. (With a modelled one,
// barometer failed and hand-flown, 7 of 10 landings were hard; without, none.)
//
// Yaw is gyro-only (no magnetometer in v1) and therefore drifts slowly; it is
// only used for short-term heading hold on the runway and during climb-out.
#ifndef FC_ATTITUDE_ESTIMATOR_H
#define FC_ATTITUDE_ESTIMATOR_H

#include "fc_math.h"

namespace fc {

class AttitudeEstimator {
 public:
  AttitudeEstimator();

  void reset();
  // Start from the attitude implied by a (stationary) accelerometer reading.
  void initFromAccel(const float accel[3]);

  // gyro: rad/s (bias already removed by caller is fine; the filter also
  // learns residual bias). accel: specific force m/s^2. airspeed < 0 means
  // unknown.
  // measured: the airspeed is good enough to tell speeding up from tilting
  // (a sensor or the camera, not a model or an assumption).
  void update(const float gyro[3], const float accel[3], float airspeed,
              float dt, bool measured = true);

  void setGains(float kp, float ki) { kp_ = kp; ki_ = ki; }
  // The change of speed the thrust and drag allow, m/s^2, for the next update
  // (tol < 0: unknown). The estimated airspeed also changes when the camera
  // comes back or the wind estimate moves, and in a gust: none of that is the
  // plane speeding up, and taken for it, it bent the pitch angle by up to 9 deg.
  void setAccelHint(float a, float tol) { hint_ = a; hintTol_ = tol; }
  // Scale (0..1) applied to the accelerometer correction. Lowered during the
  // take-off roll / roll-out, when forward acceleration would otherwise be
  // mistaken for a pitch change.
  void setAccelTrustScale(float s) { trustScale_ = s; }

  float roll() const { return roll_; }    // rad
  float pitch() const { return pitch_; }  // rad
  float yaw() const { return yaw_; }      // rad
  // Body-frame unit vector pointing DOWN (earth z) - used for tilt maths.
  Vec3 downInBody() const;
  // Rotate a body vector into the NED frame.
  Vec3 bodyToNed(const Vec3& v) const;
  // Pull the yaw toward a measured heading (rad) by at most rate*dt; roll and
  // pitch are untouched (rotation about the NED down axis).
  void correctYaw(float heading, float rate, float dt);
  // Jump the yaw to a heading (first magnetometer fix).
  void snapYaw(float heading);

  // Residual gyro bias learned in flight; it is ADDED to the readings.
  float bias(int i) const { return i == 0 ? biasX_ : i == 1 ? biasY_ : biasZ_; }

 private:
  void updateEuler();
  void rotateYaw(float angle);

  float q0_, q1_, q2_, q3_;  // body -> NED quaternion
  float biasX_, biasY_, biasZ_;  // integral feedback (rad/s)
  float kp_, ki_;
  float trustScale_;
  float hint_ = 0.0f, hintTol_ = -1.0f;
  float roll_, pitch_, yaw_;
  // Low-passed airspeed, its change, and what the accelerometer reads along
  // the nose beyond gravity, low-passed the same way (m/s, m/s2, m/s2).
  float speed_, accelX_, alongX_;
};

}  // namespace fc

#endif  // FC_ATTITUDE_ESTIMATOR_H
