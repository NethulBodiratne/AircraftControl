#include "takeoff_perf.h"

#include <math.h>

#include "fc_math.h"

namespace fc {

namespace {
const float kG = 9.80665f;
const float kClRoll = 0.3f;        // lift coefficient on the wheels
const float kReactionS = 0.3f;     // abort decision + motor spin-down
const float kReverseS = 0.3f;      // more: the propeller stops and reverses
const float kRotationS = 0.5f;     // rotation to lift-off
// A fixed-pitch propeller turning backwards pushes about half as hard as
// forwards at the same power (the blades are cambered the wrong way).
const float kReverseEff = 0.5f;
const float kClSpoiled = 0.1f;     // lift on the wheels, both ailerons up
const float kCdSpoiler = 0.02f;    // extra drag of both ailerons up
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

float stopDecel(const Params& p, float rho, float v, bool reverse, bool spoilers) {
  const float m = p.mass_kg;
  const float q = 0.5f * rho * v * v;
  const float cl = spoilers ? kClSpoiled : kClRoll;
  const float cd = p.cd0 + (spoilers ? kCdSpoiler : 0.0f);
  const float rev = reverse ? kReverseEff * p.brake_rev * p.static_thrust_n : 0.0f;
  const float drag = q * p.wing_area_m2 * cd;
  const float roll = p.runway_mu * maxf(0.0f, m * kG - q * p.wing_area_m2 * cl);
  return (rev + drag + roll) / m;
}

float reverseFor(const Params& p, float rho, float v, float decel) {
  const float rest = decel - stopDecel(p, rho, v, false, p.brake_spoiler_deg > 0.5f);
  // Thrust goes with the square of the propeller's speed.
  return minf(sqrtf(maxf(rest * p.mass_kg / (kReverseEff * maxf(p.static_thrust_n, 0.1f)), 0.0f)), p.brake_rev);
}

bool reverseBraking(const Params& p) { return p.esc_3d > 0.5f && p.brake_rev > 0.01f; }

// Largest speed V (on the dv grid) with roll(V) + reaction + stop(V) <= runway.
static float findV1(const Params& p, float rho, float runway, const float* sAt, int n, float dv,
                    bool reverse, bool spoilers, float* stopOut) {
  float v1 = 0.0f;
  if (stopOut) *stopOut = 0.0f;
  const float react = kReactionS + (reverse ? kReverseS : 0.0f);
  for (int i = 1; i <= n; ++i) {
    const float v = i * dv;
    // coasting at speed v during the reaction (no braking yet)
    float stop = v * react;
    const int m = 20;
    const float dd = v / m;
    for (int j = 0; j < m; ++j) {
      const float vv = (j + 0.5f) * dd;
      stop += vv * dd / maxf(stopDecel(p, rho, vv, reverse, spoilers), 0.05f);
    }
    if (sAt[i] + stop > runway) break;
    v1 = v;
    if (stopOut) *stopOut = stop;
  }
  return v1;
}

TakeoffSpeeds computeTakeoffSpeeds(const Params& p, float rho, float accelScale) {
  TakeoffSpeeds t;
  if (!(rho > 0.5f && rho < 1.6f)) rho = 1.225f;
  t.rho = rho;
  t.vs = sqrtf(2.0f * p.mass_kg * kG / (rho * p.wing_area_m2 * p.cl_max));
  t.vr = 1.15f * t.vs;  // margin for airspeed error and gusts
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
  t.runwayMin = canReach ? t.distRequired * (1.0f + p.runway_margin) : 1e6f;
  t.runwayLen = p.runway_length_m > 0.5f ? p.runway_length_m : minf(t.runwayMin, 1000.0f);
  t.runwayOk = canReach && t.runwayMin <= t.runwayLen;

  // V1: largest speed where roll(V) + reaction + stop(V) fits the runway,
  // braking with whatever the aircraft has (reverse thrust, spoilers).
  t.v1 = 0.0f;
  t.v1Coast = 0.0f;
  t.distStopV1 = 0.0f;
  if (canReach) {
    t.v1 = findV1(p, rho, t.runwayLen, sAt, n, dv, reverseBraking(p), p.brake_spoiler_deg > 0.5f,
                  &t.distStopV1);
    t.v1Coast = findV1(p, rho, t.runwayLen, sAt, n, dv, false, false, nullptr);
  }
  return t;
}

}  // namespace fc
