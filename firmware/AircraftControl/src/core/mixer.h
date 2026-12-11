// mixer.h - Converts pilot-style efforts into standard-convention surface
// deflections and then into servo/ESC pulse widths.
#ifndef FC_MIXER_H
#define FC_MIXER_H

#include "fc_types.h"
#include "params.h"

namespace fc {

enum ServoChannel { SERVO_AIL_L = 0, SERVO_AIL_R, SERVO_ELEV, SERVO_RUD,
                    SERVO_ESC, SERVO_COUNT };

struct Efforts {
  float roll;      // > 0 roll right
  float pitch;     // > 0 nose up
  float yaw;       // > 0 nose right
  float throttle;  // 0..1; -1..0 = reverse thrust (only with esc_3d = 1)
  float spoiler;   // 0..1: both ailerons trailing edge up (ground braking)
};

// Fills deflections (deg) and servo_us[] in `out`. When !armed the throttle
// pulse is forced to "motor off" regardless of the request: esc_min_us, or
// the centre of the range for a bidirectional (3D) ESC.
void mix(const Params& p, const Efforts& e, bool armed, FcOutputs& out);

// Inverse helper for RC pass-through: microseconds (1000..2000) -> -1..1.
float rcToEffort(uint16_t us);
float rcToThrottle(uint16_t us);

// ESC pulse width for a throttle of -1..1 (negative only with esc_3d).
uint16_t escPulse(const Params& p, float thr);

}  // namespace fc

#endif  // FC_MIXER_H
