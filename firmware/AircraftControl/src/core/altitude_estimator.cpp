#include "altitude_estimator.h"

#include "fc_math.h"

namespace fc {

void AltitudeEstimator::reset() {
  h_ = 0.0f;
  vz_ = 0.0f;
  bias_ = 0.0f;
  refPressure_ = 0.0f;
  baroAlt_ = 0.0f;
  kPos_ = 1.5f;   // 1/s
  kVel_ = 0.6f;   // 1/s^2
  kBias_ = 0.09f; // 1/s^3
  lastDt_ = 0.005f;
}

void AltitudeEstimator::holdOnGround(float accelUp, float dt) {
  h_ = 0.0f;
  vz_ = 0.0f;
  // Parked, so the true vertical acceleration is zero: whatever the sensor
  // reports is bias. Learn it slowly (time constant ~5 s).
  if (dt > 0.0f) {
    bias_ += (clampf(accelUp, -1.0f, 1.0f) - bias_) * clampf(dt * 0.2f, 0.0f, 1.0f);
  }
}

void AltitudeEstimator::predict(float accelUp, float dt) {
  if (dt <= 0.0f) return;
  lastDt_ = dt;
  // Reject absurd accelerations (e.g. touchdown impacts).
  accelUp = clampf(accelUp, -30.0f, 30.0f) - bias_;
  h_ += vz_ * dt + 0.5f * accelUp * dt * dt;
  vz_ += accelUp * dt;
}

void AltitudeEstimator::correct(float measured, float kPos, float kVel,
                                float kBias) {
  const float err = measured - h_;
  h_ += kPos * err * lastDt_;
  vz_ += kVel * err * lastDt_;
  bias_ -= kBias * err * lastDt_;
  bias_ = clampf(bias_, -1.0f, 1.0f);
}

void AltitudeEstimator::correctBaro(float pressurePa) {
  if (!hasReference()) return;
  baroAlt_ = pressureToAltitude(pressurePa, refPressure_);
  correct(baroAlt_, kPos_, kVel_, kBias_);
}

void AltitudeEstimator::correctRange(float heightM) {
  // The rangefinder is far more precise than the baro near the ground.
  correct(heightM, kPos_ * 3.0f, kVel_ * 3.0f, kBias_ * 3.0f);
}

}  // namespace fc
