#include "takeoff_perf.h"

#include <math.h>

#include "fc_math.h"

namespace fc {

namespace {
const float kG = 9.80665f;
const float kClRoll = 0.3f;        // lift coefficient on the wheels
const float kReactionS = 0.3f;     // abort decision + motor spin-down
const float kRotationS = 0.5f;     // rotation to lift-off
}  // namespace

float groundAccel(const Params& p, float rho, float v, float k) {
  const float m = p.mass_kg;
  const float q = 0.5f * rho * v * v;
  const float thrust = k * p.static_thrust_n * maxf(0.0f, 1.0f - v / p.prop_speed_mps);
  const float drag = q * p.wing_area_m2 * p.cd0;
  const float lift = q * p.wing_area_m2 * kClRoll;
  const float roll = p.runway_mu * maxf(0.0f, m * kG - lift);
  return (thrust - drag - roll) / m;
}

// Deceleration with the motor off (positive number).
static float stopDecel(const Params& p, float rho, float v) {
  return -groundAccel(p, rho, v, 0.0f);
}

TakeoffSpeeds computeTakeoffSpeeds(const Params& p, float rho, float accelScale) {
  TakeoffSpeeds t;
  if (!(rho > 0.5f && rho < 1.6f)) rho = 1.225f;
  t.rho = rho;
  t.vs = sqrtf(2.0f * p.mass_kg * kG / (rho * p.wing_area_m2 * p.cl_max));
  t.vr = 1.1f * t.vs;
  t.v2 = 1.2f * t.vs;
  if (p.vspeeds_auto < 0.5f) {  // manual: rotate speed parameter
    t.vr = p.rotate_speed_mps;
    t.v2 = maxf(t.v2, t.vr * 1.1f);
  }
  const float k = clampf(accelScale, 0.2f, 2.0f);
  t.accel0 = groundAccel(p, rho, 0.0f, k);

  // Integrate the roll in speed steps: ds = v dv / a.
  const int n = 60;
  const float dv = t.vr / n;
  float s = 0.0f;
  bool canReach = t.accel0 > 0.05f;
  // distance to each speed, for the V1 search
  float sAt[61];
  sAt[0] = 0.0f;
  for (int i = 0; i < n && canReach; ++i) {
    const float v = (i + 0.5f) * dv;
    const float a = groundAccel(p, rho, v, k);
    if (a <= 0.05f) { canReach = false; break; }
    s += v * dv / a;
    sAt[i + 1] = s;
  }
  t.distVr = canReach ? s : 1e6f;
  t.distRequired = canReach ? s + t.vr * kRotationS : 1e6f;
  t.runwayOk = canReach && t.distRequired <= p.runway_length_m;

  // V1: largest speed where roll(V) + reaction + stop(V) fits the runway.
  t.v1 = 0.0f;
  t.distStopV1 = 0.0f;
  if (canReach) {
    for (int i = 1; i <= n; ++i) {
      const float v = i * dv;
      float stop = v * kReactionS;
      // stopping distance: integrate v dv / decel from v to 0
      const int m = 20;
      const float dd = v / m;
      for (int j = 0; j < m; ++j) {
        const float vv = (j + 0.5f) * dd;
        stop += vv * dd / maxf(stopDecel(p, rho, vv), 0.05f);
      }
      if (sAt[i] + stop <= p.runway_length_m) {
        t.v1 = v;
        t.distStopV1 = stop;
      } else {
        break;
      }
    }
  }
  return t;
}

}  // namespace fc
