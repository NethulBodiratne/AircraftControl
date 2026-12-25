// readiness.h - "Wait until everything is ready" before a take-off.
//
// The checks in FlightController::tryArm() (IMUs, calibration, battery,
// barometers, runway, mission, plane still) decide whether the plane may
// fly at all; they are never skipped. The items here are the ones worth
// WAITING for: after the arm request the flight core sits in WAITRDY with
// the motor off until they are all ready (ready_wait_s at most), counts
// down (arm_countdown_s) and only then arms. The pilot may skip them
// ("arm override").
#ifndef FC_READINESS_H
#define FC_READINESS_H

#include <stdint.h>

namespace fc {

enum ReadyBit : uint8_t {
  READY_PI = 1,      // Pi fitted but not reporting HEALTH_MODE_READY
  READY_RANGE = 2,   // rangefinder silent, or not reading the ground
  READY_GEAR = 4,    // retractable gear not confirmed down
  READY_LINK = 8,    // ground link lost, slim or long range
  READY_LOG = 16     // flight log not working: a warning, never waited for
};

// What the board knows and the flight core cannot see. All 0 = "not
// fitted": nothing to wait for (bench boards and the plain simulator).
struct ReadyInputs {
  uint8_t pi;     // 1 = a Pi is fitted
  uint8_t range;  // 1 = a rangefinder belongs on this aircraft
  uint8_t link;   // 0 none expected, 1 lost, 2 heard but poor, 3 good enough
  uint8_t log;    // 0 none expected, 1 not working, 2 working
};

enum ReadyStage : uint8_t { READY_IDLE = 0, READY_WAITING = 1, READY_COUNTDOWN = 2 };

struct ReadyStatus {
  uint8_t stage;    // ReadyStage
  uint8_t unmet;    // ReadyBit mask, evaluated all the time on the ground
  uint8_t skipped;  // 1 = the pilot chose to go without waiting
  float left_s;     // waiting: until it gives up; countdown: until the motor starts
};

// Why a wait or countdown ended without a take-off (EV_CANCEL_*, in this order).
enum ReadyCancel : uint8_t { CANCEL_RELEASED = 1, CANCEL_LINK = 2, CANCEL_MOVED = 3, CANCEL_NOT_READY = 4 };

}  // namespace fc

#endif  // FC_READINESS_H
