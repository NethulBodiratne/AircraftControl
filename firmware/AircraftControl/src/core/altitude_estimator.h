// altitude_estimator.h - Height and climb-rate estimate.
//
// Uses a third-order complementary filter: vertical acceleration (IMU,
// rotated to earth frame) is integrated for a smooth, low-latency estimate,
// the barometer corrects long-term drift, and a third state learns the
// accelerometer's vertical bias (without it, a tiny accel offset shows up as
// a permanent false climb/sink rate). Near the ground a valid
// downward rangefinder also corrects the estimate (and gives the AGL height
// used for flare and touchdown detection).
#ifndef FC_ALTITUDE_ESTIMATOR_H
#define FC_ALTITUDE_ESTIMATOR_H

#include <math.h>

namespace fc {

class AltitudeEstimator {
 public:
  AltitudeEstimator() { reset(); }

  void reset();
  // Parked: pin height and climb rate to zero, keep the learned accel bias
  // updating from the (known) zero climb rate.
  void holdOnGround(float accelUp, float dt);
  // Zero the barometric reference (call on the ground, before take-off).
  void setGroundReference(float pressurePa) { refPressure_ = pressurePa; }
  bool hasReference() const { return refPressure_ > 0.0f; }
  float groundReference() const { return refPressure_; }

  // accelUp: earth-frame vertical acceleration, up positive, gravity removed.
  void predict(float accelUp, float dt);
  void correctBaro(float pressurePa);
  // Height measured by a downward rangefinder, already tilt-compensated.
  void correctRange(float heightM);
  // Height from another source (VIO, when no barometer works), at the
  // barometer's gains.
  void correctHeight(float heightM) { correct(heightM, kPos_, kVel_, kBias_); }
  // No height from anywhere: a rough climb rate keeps the integrated
  // acceleration from running away (it did, to a kilometre in two minutes).
  void correctClimb(float vz, float dt) {
    const float e = vz - vz_;
    vz_ += 0.6f * e * dt;
    bias_ -= 0.05f * e * dt;
    bias_ = bias_ > 1.0f ? 1.0f : bias_ < -1.0f ? -1.0f : bias_;
  }
  // The height it had was a guess, this one is measured: no climb rate from
  // the difference.
  void setHeight(float heightM) { h_ = heightM; }

  float altitude() const { return h_; }   // m, up +, above take-off point
  float climbRate() const { return vz_; } // m/s, up +
  float accelBias() const { return bias_; }
  float baroAltitude() const { return baroAlt_; }

  void setGains(float kBaroPos, float kBaroVel) {
    kPos_ = kBaroPos;
    kVel_ = kBaroVel;
    // Third-order filter: k3 ~ (k2/3)^1.5 keeps the poles well damped.
    const float k = kBaroVel / 3.0f;
    kBias_ = k * sqrtf(k > 0.0f ? k : 0.0f);
  }

 private:
  void correct(float measured, float kPos, float kVel, float kBias);

  float h_, vz_, bias_;
  float refPressure_;
  float baroAlt_;
  float kPos_, kVel_, kBias_;
  float lastDt_;
};

}  // namespace fc

#endif  // FC_ALTITUDE_ESTIMATOR_H
