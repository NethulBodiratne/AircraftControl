// takeoff_perf.h - take-off speeds and distances from the runway and the
// aircraft data (parameters), the way a full-size crew computes them:
//
//   VS  stall speed            sqrt(2 m g / (rho S CLmax))
//   VR  rotate                 1.15 VS (rotate_speed_mps when
//                              vspeeds_auto = 0)
//   V2  take-off safety speed  1.2 VS: held at least until clear of obstacles
//   V1  stopping speed         the highest speed from which the plane can
//                              still stop on the runway left. One motor: a
//                              dead motor or weak thrust aborts at any speed
//                              (above V1 it may run off the end, slower);
//                              veering aborts only below V1. Never above VR.
//
// The ground roll is integrated in small speed steps: thrust falling off
// linearly with speed (static_thrust_n .. 0 at prop_speed_mps), drag
// (cd0), rolling resistance runway_mu x (weight - lift). The wheels have
// no brakes; stopping uses rolling resistance, drag, and - when fitted -
// reverse thrust from a bidirectional ESC (esc_3d, brake_rev; half as
// effective as forward thrust, 0.3 s more to reverse the propeller) and
// both ailerons raised as spoilers (less lift on the wheels, more drag),
// after a 0.3 s reaction.
// The required distance is the roll to VR plus 0.5 s of rotation.
#ifndef FC_TAKEOFF_PERF_H
#define FC_TAKEOFF_PERF_H

#include "params.h"

namespace fc {

struct TakeoffSpeeds {
  float vs, v1, vr, v2;     // m/s
  float accel0;             // m/s^2 at the start of the roll
  float distVr;             // m to reach VR
  float distRequired;       // m including rotation
  float distStopV1;         // m to stop from V1 (incl. reaction)
  float v1Coast;            // m/s: V1 if it could only coast to a stop
  float rho;                // kg/m^3 used
  float runwayMin;          // m: distRequired + runway_margin of it, the shortest runway allowed
  float runwayLen;          // m used: runway_length_m, or runwayMin while that is 0
  bool runwayOk;            // runwayMin <= runway length
};

// rho: air density (pass 1.225 if unknown). accelScale: measured / predicted
// acceleration (1 = as predicted), to recompute with the real thrust.
TakeoffSpeeds computeTakeoffSpeeds(const Params& p, float rho,
                                   float accelScale = 1.0f);

// Ground-roll acceleration at speed v (m/s^2) with thrust scaled by k.
float groundAccel(const Params& p, float rho, float v, float k);

// Deceleration on the ground at speed v (positive), motor off or reversed.
// Reverse throttle (0..1) for a wanted deceleration, on top of what drag,
// wheels and spoilers do by themselves.
float reverseFor(const Params& p, float rho, float v, float decel);

float stopDecel(const Params& p, float rho, float v, bool reverse, bool spoilers);

// True when the parameters allow reverse-thrust braking.
bool reverseBraking(const Params& p);

}  // namespace fc

#endif  // FC_TAKEOFF_PERF_H
