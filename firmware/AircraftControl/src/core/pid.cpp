#include "pid.h"

#include "fc_math.h"

namespace fc {

float Pid::update(const PidGains& g, float error, float measuredRate,
                  float dt, float feedForward, bool allowIntegrate) {
  if (dt <= 0.0f) dt = 1e-3f;

  const float p = g.kp * error;
  const float d = -g.kd * measuredRate;  // damping opposes motion
  const float unsat = p + integrator_ + d + feedForward;

  // Conditional integration: do not integrate further into saturation.
  if (allowIntegrate && g.ki > 0.0f) {
    const bool satHigh = unsat >= g.outMax && error > 0.0f;
    const bool satLow = unsat <= g.outMin && error < 0.0f;
    if (!satHigh && !satLow) {
      integrator_ += g.ki * error * dt;
      integrator_ = clampf(integrator_, -g.iLimit, g.iLimit);
    }
  } else if (g.ki <= 0.0f) {
    integrator_ = 0.0f;
  }

  return clampf(p + integrator_ + d + feedForward, g.outMin, g.outMax);
}

}  // namespace fc
