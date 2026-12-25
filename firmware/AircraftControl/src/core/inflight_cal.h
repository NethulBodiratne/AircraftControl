// inflight_cal.h - Learns settings in flight that cannot be known before the
// real aircraft is built and flown:
//
//   CAL_TRIM        aileron / elevator trim: the steady effort the controllers
//                   need in straight, level flight is moved into the trims so
//                   the integrators return to zero (like the trim tabs a pilot
//                   would set). Compensates for a warped wing, CG offsets,
//                   motor torque, servo-horn errors.
//   CAL_THROTTLE    cruise throttle (no pitot): adjusted until level flight
//                   needs the designed cruise pitch attitude. Too little
//                   power shows up as a nose-high attitude (slow, close to
//                   stall); too much as nose-low.
//   CAL_ROLL_GAIN   control effectiveness: short aileron / elevator doublets
//   CAL_PITCH_GAIN  measure how fast the aircraft responds (rad/s per unit of
//                   effort). The attitude gains are then scaled so the loop
//                   behaves like the reference model they were tuned on.
//   CAL_SPEED       best cruise speed: level flight at five
//                   airspeeds from cal_spd_lo to cal_spd_hi x cruise speed,
//                   averaging the power drawn at each (battery V x A when a
//                   current sensor is fitted, otherwise a throttle-based
//                   estimate). A parabola through power(speed) gives the speed
//                   of least power per distance (cruise_obj 0, range) or of
//                   least power (cruise_obj 1, endurance); it becomes
//                   cruise_speed_mps. Without a pitot the speeds are the
//                   tuner's estimate (eco_speed.h): the sweep waits until that
//                   is trusted, starts at the slowest speed it allows, and the
//                   result stays with the tuner (cruise_speed_mps, which the
//                   landing plan uses too, is left alone).
//
// Learning only happens in steady, straight flight (the flight controller
// decides when that is), high enough above the ground, and each test is
// aborted if the attitude goes beyond small limits. Results go straight into
// the live parameters; "save" keeps them.
#ifndef FC_INFLIGHT_CAL_H
#define FC_INFLIGHT_CAL_H

#include <stdint.h>

#include "mixer.h"
#include "params.h"
#include "pid.h"

namespace fc {

enum CalBits {
  CAL_TRIM = 1,
  CAL_THROTTLE = 2,
  CAL_ROLL_GAIN = 4,
  CAL_PITCH_GAIN = 8,
  CAL_SPEED = 16,
  CAL_ALL = 31
};
const int kCalItems = 5;
const int kSpdPts = 5;

struct CalStatus {
  uint8_t mask;          // requested items (CalBits)
  uint8_t done;          // finished items (CalBits)
  uint8_t progress[kCalItems];  // 0..100 per item: trim, throttle, roll, pitch, speed
  uint8_t test;          // 0 none, 1 roll doublet, 2 pitch doublet running
  float trim_roll, trim_pitch;   // learned trims (effort units)
  float thr_cruise;              // learned cruise throttle
  float roll_eff, pitch_eff;     // measured rad/s per unit effort (0 = n/a)
  float roll_ratio, pitch_ratio; // gain scale applied (1 = unchanged)
  float speed_best;              // learned cruise speed, m/s (0 = not yet / n/a)
  uint8_t speed_n;               // sweep points measured
  uint8_t power_measured;        // 1 = power from the current sensor
  float spd_v[kSpdPts], spd_p[kSpdPts];  // sweep: airspeed (m/s), power (W or estimate)
};

struct CalInput {
  bool straight;      // controller says: wings-level straight segment
  float agl;          // m
  float roll, pitch;  // rad
  float p, q, r;      // rad/s, bias-corrected
  float vz, vzSp;     // m/s
  float altErr;       // m (setpoint - altitude)
  bool speedLoop;     // throttle is controlled by airspeed (pitot fitted)
  bool sweepOk;       // the phase lets the speed sweep run (calibration racetrack)
  float airspeed;     // m/s
  float power;        // W drawn from the battery, or an estimate
  bool powerMeasured; // power comes from a current sensor
  float dt;
  // No pitot: airspeed estimated by the speed tuner.
  bool speedEst;      // the tuner runs: wait for it
  bool speedEstOk;    // ... and its airspeed is trusted (then in `airspeed`)
  float speedFloor;   // m/s, slowest it allows
  float speedBest;    // m/s, best range speed it has found
};

class InflightCal {
 public:
  InflightCal();
  void reset(uint8_t mask, const Params& p);
  // Runs after the controllers. May override efforts during a doublet and
  // writes results into the parameters. Returns the CalBits that finished
  // in this call (for events).
  uint8_t update(const CalInput& in, Params& p, Efforts& e, Pid& rollPid,
                 Pid& pitchPid);
  const CalStatus& status() const { return st_; }
  bool allDone() const { return st_.mask && (st_.done & st_.mask) == st_.mask; }
  bool testRunning() const { return test_ != TEST_NONE; }
  // Airspeed the controller should hold for the cruise-speed sweep (0 = none).
  float speedTarget() const { return speedTarget_; }
  // The flight ends before the sweep did: give it up (true if it was pending).
  bool dropSpeed() {
    if (!(st_.mask & ~st_.done & CAL_SPEED)) return false;
    st_.done |= CAL_SPEED;
    speedTarget_ = 0.0f;
    return true;
  }
  // Best speed from a measured sweep: fits power = a + b v + c v^2.
  static float bestSpeed(const float* v, const float* pw, int n, bool endurance);

 private:
  enum Test { TEST_NONE = 0, TEST_ROLL, TEST_PITCH };
  enum Stage { ST_PULSE1, ST_PULSE2, ST_SETTLE };
  void finishGain(bool roll, Params& p);

  CalStatus st_;
  float steadyS_;
  // trim
  float trimT_, trimSumR_, trimSumP_;
  // throttle
  float thrT_, thrSumPitch_;
  uint8_t thrIter_, thrStable_;
  float thrStart_;
  // gain tests
  Test test_;
  Stage stage_;
  float stageT_;
  float hold_;          // effort held during the doublet
  float rate0_, rate1_; // rate at start and end of pulse 1
  float sumK_[2];
  uint8_t nK_[2];
  float effLp_[2];      // low-passed roll / pitch effort
  float sinceTestS_;
  // cruise-speed sweep
  uint8_t spdIdx_;
  float spdBase_, spdLo_, spdHi_, spdSettleS_, spdT_, spdSumV_, spdSumP_;
  float speedTarget_;
};

}  // namespace fc

#endif  // FC_INFLIGHT_CAL_H
