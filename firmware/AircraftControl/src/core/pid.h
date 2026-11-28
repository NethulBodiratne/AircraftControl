// pid.h - PID controller used by every control loop.
//
// Fixes over the rough draft:
//  * The derivative acts on the MEASURED RATE (gyro or climb rate) with the
//    correct negative sign, so it always damps motion and never "kicks" when
//    the setpoint changes.
//  * Integrator is clamped and frozen while the output is saturated in the
//    same direction (anti-windup).
//  * All state lives inside the object, and reset() clears it on mode changes.
#ifndef FC_PID_H
#define FC_PID_H

namespace fc {

struct PidGains {
  float kp;
  float ki;
  float kd;        // multiplies the measured rate (damping)
  float iLimit;    // max |integrator contribution| (output units)
  float outMin;
  float outMax;
};

class Pid {
 public:
  Pid() : integrator_(0.0f) {}

  void reset() { integrator_ = 0.0f; }

  // error = setpoint - measurement.
  // measuredRate = d(measurement)/dt from a sensor (e.g. gyro). Pass 0 for
  // no damping term. feedForward is added before saturation.
  float update(const PidGains& g, float error, float measuredRate, float dt,
               float feedForward = 0.0f, bool allowIntegrate = true);

  float integrator() const { return integrator_; }
  void setIntegrator(float v) { integrator_ = v; }

 private:
  float integrator_;  // already scaled by ki (output units)
};

}  // namespace fc

#endif  // FC_PID_H
