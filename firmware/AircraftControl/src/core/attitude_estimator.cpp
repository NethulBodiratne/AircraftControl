#include "attitude_estimator.h"

namespace fc {

AttitudeEstimator::AttitudeEstimator()
    : kp_(1.0f), ki_(0.02f), trustScale_(1.0f) {
  reset();
}

void AttitudeEstimator::reset() {
  q0_ = 1.0f;
  q1_ = q2_ = q3_ = 0.0f;
  biasX_ = biasY_ = biasZ_ = 0.0f;
  roll_ = pitch_ = yaw_ = 0.0f;
  speed_ = -1.0f;
  accelX_ = alongX_ = 0.0f;
}

void AttitudeEstimator::initFromAccel(const float accel[3]) {
  // Gravity direction (down) in body = -specific force.
  const float dx = -accel[0], dy = -accel[1], dz = -accel[2];
  const float roll = atan2f(dy, dz);
  const float pitch = atan2f(-dx, sqrtf(dy * dy + dz * dz));
  const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  // yaw = 0
  q0_ = cr * cp;
  q1_ = sr * cp;
  q2_ = cr * sp;
  q3_ = -sr * sp;
  biasX_ = biasY_ = biasZ_ = 0.0f;
  updateEuler();
}

Vec3 AttitudeEstimator::downInBody() const {
  // Third row of the body->NED rotation matrix.
  Vec3 v = {2.0f * (q1_ * q3_ - q0_ * q2_), 2.0f * (q2_ * q3_ + q0_ * q1_),
            q0_ * q0_ - q1_ * q1_ - q2_ * q2_ + q3_ * q3_};
  return v;
}

Vec3 AttitudeEstimator::bodyToNed(const Vec3& v) const {
  const float r00 = 1 - 2 * (q2_ * q2_ + q3_ * q3_);
  const float r01 = 2 * (q1_ * q2_ - q0_ * q3_);
  const float r02 = 2 * (q1_ * q3_ + q0_ * q2_);
  const float r10 = 2 * (q1_ * q2_ + q0_ * q3_);
  const float r11 = 1 - 2 * (q1_ * q1_ + q3_ * q3_);
  const float r12 = 2 * (q2_ * q3_ - q0_ * q1_);
  const float r20 = 2 * (q1_ * q3_ - q0_ * q2_);
  const float r21 = 2 * (q2_ * q3_ + q0_ * q1_);
  const float r22 = 1 - 2 * (q1_ * q1_ + q2_ * q2_);
  Vec3 r = {r00 * v.x + r01 * v.y + r02 * v.z,
            r10 * v.x + r11 * v.y + r12 * v.z,
            r20 * v.x + r21 * v.y + r22 * v.z};
  return r;
}

void AttitudeEstimator::update(const float gyro[3], const float accel[3],
                               float airspeed, float dt, bool measured) {
  float gx = gyro[0], gy = gyro[1], gz = gyro[2];

  // Remove centripetal acceleration (omega x v with v = [V,0,0]).
  float fx = accel[0], fy = accel[1], fz = accel[2];
  if (airspeed > 3.0f) {
    fy -= airspeed * gz;   // a_y = V r
    fz += airspeed * gy;   // a_z = -V q
  }
  if (airspeed > 3.0f && measured) {
    // a_x = dV/dt. The airspeed's change is only known through a low pass; the
    // accelerometer's own reading beyond gravity goes through the same one, or
    // every start and end of a braking would still look like a pitch angle. A
    // jump (another source for the airspeed) is not a change of speed.
    const float tau = 0.3f, k = clampf(dt / tau, 0.0f, 1.0f);
    const float gx0 = -kGravity * downInBody().x;  // what gravity alone gives
    if (speed_ < 0.0f) {
      speed_ = airspeed;
      accelX_ = alongX_ = 0.0f;
    }
    if (absf(airspeed - speed_ - accelX_ * tau) > 2.0f) speed_ = airspeed - accelX_ * tau;
    accelX_ = clampf((airspeed - speed_) / tau, -6.0f, 6.0f);
    speed_ += accelX_ * tau * k;
    alongX_ += (fx - gx0 - alongX_) * k;
    const float ax = hintTol_ >= 0.0f ? clampf(accelX_, hint_ - hintTol_, hint_ + hintTol_) : accelX_;
    fx = gx0 + alongX_ - ax;
  } else {
    speed_ = -1.0f;
  }
  // Measured "down" direction = -specific force (valid when unaccelerated).
  Vec3 m = {-fx, -fy, -fz};
  const float mn = norm(m);

  if (mn > 1e-3f) {
    // Trust the accelerometer only near 1 g.
    const float ratio = mn / kGravity;
    float trust = 1.0f - absf(ratio - 1.0f) * 4.0f;  // 0 at +/-25 %
    trust = clampf(trust, 0.0f, 1.0f) * trustScale_;
    if (trust > 0.0f) {
      m.x /= mn;
      m.y /= mn;
      m.z /= mn;
      const Vec3 v = downInBody();
      // Correction rate that rotates the estimate toward the measurement.
      const Vec3 e = cross(m, v);
      // Learn gyro bias only in calm, unaccelerated conditions; learning
      // during turns would absorb modelling errors as "bias" and drift later.
      const float rate = sqrtf(gx * gx + gy * gy + gz * gz);
      if (ki_ > 0.0f && trust > 0.8f && rate < 0.1f &&
          absf(accelX_) < 0.5f) {
        biasX_ += ki_ * trust * e.x * dt;
        biasY_ += ki_ * trust * e.y * dt;
        biasZ_ += ki_ * trust * e.z * dt;
        const float bl = 0.03f;  // rad/s limit on learned residual bias
        biasX_ = clampf(biasX_, -bl, bl);
        biasY_ = clampf(biasY_, -bl, bl);
        biasZ_ = clampf(biasZ_, -bl, bl);
      }
      gx += kp_ * trust * e.x;
      gy += kp_ * trust * e.y;
      gz += kp_ * trust * e.z;
    }
  }
  gx += biasX_;
  gy += biasY_;
  gz += biasZ_;

  // Quaternion kinematics: qdot = 0.5 * q (x) [0, w]
  const float hdt = 0.5f * dt;
  const float a0 = q0_, a1 = q1_, a2 = q2_, a3 = q3_;
  q0_ += (-a1 * gx - a2 * gy - a3 * gz) * hdt;
  q1_ += (a0 * gx + a2 * gz - a3 * gy) * hdt;
  q2_ += (a0 * gy - a1 * gz + a3 * gx) * hdt;
  q3_ += (a0 * gz + a1 * gy - a2 * gx) * hdt;
  const float n = sqrtf(q0_ * q0_ + q1_ * q1_ + q2_ * q2_ + q3_ * q3_);
  if (n > 1e-6f) {
    q0_ /= n;
    q1_ /= n;
    q2_ /= n;
    q3_ /= n;
  } else {
    reset();
  }
  updateEuler();
}

void AttitudeEstimator::updateEuler() {
  roll_ = atan2f(2.0f * (q0_ * q1_ + q2_ * q3_),
                 1.0f - 2.0f * (q1_ * q1_ + q2_ * q2_));
  float s = 2.0f * (q0_ * q2_ - q3_ * q1_);
  s = clampf(s, -1.0f, 1.0f);
  pitch_ = asinf(s);
  yaw_ = atan2f(2.0f * (q0_ * q3_ + q1_ * q2_),
                1.0f - 2.0f * (q2_ * q2_ + q3_ * q3_));
}

// Pre-multiply by a rotation about NED z: q' = qz(angle) * q.
void AttitudeEstimator::rotateYaw(float angle) {
  const float c = cosf(0.5f * angle), z = sinf(0.5f * angle);
  const float a0 = q0_, a1 = q1_, a2 = q2_, a3 = q3_;
  q0_ = c * a0 - z * a3;
  q1_ = c * a1 - z * a2;
  q2_ = c * a2 + z * a1;
  q3_ = c * a3 + z * a0;
  const float n = sqrtf(q0_ * q0_ + q1_ * q1_ + q2_ * q2_ + q3_ * q3_);
  if (n > 1e-6f) { q0_ /= n; q1_ /= n; q2_ /= n; q3_ /= n; }
  updateEuler();
}

void AttitudeEstimator::correctYaw(float heading, float rate, float dt) {
  const float err = wrapPi(heading - yaw_);
  rotateYaw(err * clampf(rate * dt, 0.0f, 1.0f));  // time constant 1/rate
}

void AttitudeEstimator::snapYaw(float heading) {
  rotateYaw(wrapPi(heading - yaw_));
}

}  // namespace fc
