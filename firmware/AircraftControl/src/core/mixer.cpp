#include "mixer.h"

#include "fc_math.h"

namespace fc {

namespace {
uint16_t toServo(float deg, float trimUs, float reversed, float usPerDeg) {
  float us = deg * usPerDeg;
  if (reversed > 0.5f) us = -us;
  us += trimUs;
  us = clampf(us, 900.0f, 2100.0f);  // never exceed safe servo limits
  return static_cast<uint16_t>(us + 0.5f);
}
}  // namespace

void mix(const Params& p, const Efforts& e, bool armed, FcOutputs& out) {
  const float roll = clampf(e.roll, -1.0f, 1.0f);
  const float pitch = clampf(e.pitch, -1.0f, 1.0f);
  const float yaw = clampf(e.yaw, -1.0f, 1.0f);
  float thr = clampf(e.throttle, p.esc_3d > 0.5f ? -1.0f : 0.0f, 1.0f);
  if (!armed) thr = 0.0f;
  const float spoil = clampf(e.spoiler, 0.0f, 1.0f) * p.brake_spoiler_deg;

  // Standard convention (positive = trailing edge DOWN on each aileron and
  // the elevator, trailing edge LEFT on the rudder):
  //   roll right  -> left aileron TE down (+), right aileron TE up (-)
  //   nose up     -> elevator TE up (-)
  //   nose right  -> rudder TE right (-)
  out.aileron_left_deg = clampf(roll * p.ail_max_deg - spoil, -p.ail_max_deg, p.ail_max_deg);
  out.aileron_right_deg = clampf(-roll * p.ail_max_deg - spoil, -p.ail_max_deg, p.ail_max_deg);
  out.elevator_deg = -pitch * p.elev_max_deg;
  out.rudder_deg = -yaw * p.rud_max_deg;
  out.throttle = thr;

  out.servo_us[SERVO_AIL_L] = toServo(out.aileron_left_deg,
      p.srv_trim_ail_l_us, p.srv_rev_ail_l, p.servo_us_per_deg);
  out.servo_us[SERVO_AIL_R] = toServo(out.aileron_right_deg,
      p.srv_trim_ail_r_us, p.srv_rev_ail_r, p.servo_us_per_deg);
  out.servo_us[SERVO_ELEV] = toServo(out.elevator_deg, p.srv_trim_elev_us,
      p.srv_rev_elev, p.servo_us_per_deg);
  out.servo_us[SERVO_RUD] = toServo(out.rudder_deg, p.srv_trim_rud_us,
      p.srv_rev_rud, p.servo_us_per_deg);
  out.servo_us[SERVO_ESC] = escPulse(p, thr);
  out.armed = armed ? 1 : 0;
}

uint16_t escPulse(const Params& p, float thr) {
  if (p.esc_3d > 0.5f) {  // centre = stop, up = forward, down = reverse
    const float mid = 0.5f * (p.esc_min_us + p.esc_max_us);
    return static_cast<uint16_t>(mid + clampf(thr, -1.0f, 1.0f) * (p.esc_max_us - mid) + 0.5f);
  }
  return static_cast<uint16_t>(
      p.esc_min_us + clampf(thr, 0.0f, 1.0f) * (p.esc_max_us - p.esc_min_us) + 0.5f);
}

float rcToEffort(uint16_t us) {
  return clampf((static_cast<float>(us) - 1500.0f) / 500.0f, -1.0f, 1.0f);
}

float rcToThrottle(uint16_t us) {
  return clampf((static_cast<float>(us) - 1000.0f) / 1000.0f, 0.0f, 1.0f);
}

}  // namespace fc
