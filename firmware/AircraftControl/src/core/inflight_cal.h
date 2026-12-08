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
  CAL_ALL = 15
};

struct CalStatus {
  uint8_t mask;          // requested items (CalBits)
  uint8_t done;          // finished items (CalBits)
  uint8_t progress[4];   // 0..100 per item: trim, throttle, roll, pitch
  uint8_t test;          // 0 none, 1 roll doublet, 2 pitch doublet running
  float trim_roll, trim_pitch;   // learned trims (effort units)
  float thr_cruise;              // learned cruise throttle
  float roll_eff, pitch_eff;     // measured rad/s per unit effort (0 = n/a)
  float roll_ratio, pitch_ratio; // gain scale applied (1 = unchanged)
};

struct CalInput {
  bool straight;      // controller says: wings-level straight segment
  float agl;          // m
  float roll, pitch;  // rad
  float p, q, r;      // rad/s, bias-corrected
  float vz, vzSp;     // m/s
  float altErr;       // m (setpoint - altitude)
  bool speedLoop;     // throttle is controlled by airspeed (pitot fitted)
  float dt;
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
};

}  // namespace fc

#endif  // FC_INFLIGHT_CAL_H
