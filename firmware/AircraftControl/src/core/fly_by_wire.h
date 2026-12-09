// fly_by_wire.h - the "middleman" between the pilot and the airframe.
//
// Every manual input (RC transmitter or the ground station's sticks) goes
// through here before anything moves. Two laws:
//
//   DIRECT (fbw_mode 0)  sticks -> surfaces, with a centre deadband, expo and
//                        a throttle slew limit. The learned trims are added.
//   STABILIZED (fbw_mode 1, default) - in the air the sticks are requests,
//                        not surface positions:
//       roll stick     bank angle, up to fbw_bank_max_deg; centred = wings
//                      level
//       pitch stick    climb or sink rate (climb_max_mps / sink_max_mps);
//                      centred = hold the altitude where it was let go
//       yaw stick      added to the automatic turn coordination
//       throttle       throttle, slew-limited
//     with envelope protection: attitude limits (fbw_pitch_min/max_deg,
//     bank), and below 1.2 x stall speed (or when the elevator is at its
//     stop without climbing) the nose is lowered, the wings levelled and
//     the throttle raised, whatever the pilot does. On the ground both laws
//     act as DIRECT so the take-off roll is steered by hand.
//
// Hand-over from the autopilot to stabilized manual keeps the controllers'
// state, so letting go of the sticks right after taking over keeps the
// plane flying level at the altitude it was at.
#ifndef FC_FLY_BY_WIRE_H
#define FC_FLY_BY_WIRE_H

#include "fc_math.h"
#include "params.h"

namespace fc {

struct PilotInput {
  float roll, pitch, yaw;  // -1..1 (pitch + = nose up / stick back)
  float throttle;          // 0..1
};

struct FbwCommand {
  bool stabilized;         // false: use the direct surface efforts below
  // direct law
  float roll, pitch, yaw;  // efforts -1..1
  // stabilized law (setpoints for the attitude/altitude loops)
  float bankSp;            // rad
  bool holdAlt;            // true: altSp, false: vzSp
  float altSp;             // m
  float vzSp;              // m/s
  float yawAdd;            // rudder effort added to turn coordination
  float pitchMin, pitchMax;  // rad
  // both
  float throttle;          // target, 0..1 (slew applied by the caller)
};

class FlyByWire {
 public:
  FlyByWire() { reset(); }
  void reset() { altCaptured_ = false; altSp_ = 0.0f; centredS_ = 0.0f; }

  // Shape one stick: deadband, then expo (x^3 blend).
  static float shape(float x, float expo, float deadband = 0.03f);

  // alt/vz: current estimates. Returns the command for this cycle.
  FbwCommand update(const PilotInput& in, const Params& p, bool airborne,
                    float alt, float vz, float dt);

  bool holdingAltitude() const { return altCaptured_; }

 private:
  bool altCaptured_;
  float altSp_;
  float centredS_;
};

}  // namespace fc

#endif  // FC_FLY_BY_WIRE_H
