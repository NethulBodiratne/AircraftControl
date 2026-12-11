#include "fly_by_wire.h"

#include <math.h>

namespace fc {

namespace {
const float kDeg = 0.01745329f;
}

float FlyByWire::shape(float x, float expo, float deadband) {
  x = clampf(x, -1.0f, 1.0f);
  const float a = absf(x);
  if (a <= deadband) return 0.0f;
  float y = (a - deadband) / (1.0f - deadband);
  y = (1.0f - expo) * y + expo * y * y * y;
  return x < 0.0f ? -y : y;
}

FbwCommand FlyByWire::update(const PilotInput& in, const Params& p,
                             bool airborne, float alt, float vz, float dt) {
  FbwCommand c;
  c.roll = shape(in.roll, p.fbw_expo);
  c.pitch = shape(in.pitch, p.fbw_expo);
  c.yaw = shape(in.yaw, p.fbw_expo);
  c.throttle = clampf(in.throttle, 0.0f, 1.0f);
  c.stabilized = airborne && p.fbw_mode > 0.5f;
  c.bankSp = 0.0f;
  c.holdAlt = false;
  c.altSp = alt;
  c.vzSp = 0.0f;
  c.yawAdd = 0.0f;
  c.pitchMin = p.fbw_pitch_min_deg * kDeg;
  c.pitchMax = p.fbw_pitch_max_deg * kDeg;
  if (!c.stabilized) {
    altCaptured_ = false;
    return c;
  }

  // Stabilized: bank from the roll stick (linear in the shaped stick).
  c.bankSp = c.roll * p.fbw_bank_max_deg * kDeg;
  c.yawAdd = 0.6f * c.yaw;

  // Pitch stick: climb/sink rate; centred for 0.3 s = hold the altitude
  // reached (captured with a little lead so it does not overshoot).
  if (c.pitch != 0.0f) {
    altCaptured_ = false;
    centredS_ = 0.0f;
    c.vzSp = c.pitch > 0.0f ? c.pitch * p.climb_max_mps : c.pitch * p.sink_max_mps;
  } else {
    centredS_ += dt;
    if (!altCaptured_ && centredS_ >= 0.3f) {
      altCaptured_ = true;
      altSp_ = alt + clampf(vz, -2.0f, 2.0f) * 0.4f;
    }
    if (altCaptured_) {
      c.holdAlt = true;
      c.altSp = altSp_;
    } else {
      c.vzSp = 0.0f;  // level off while the hold is being captured
    }
  }
  if (c.holdAlt) altSp_ = clampf(altSp_, 1.0f, p.max_alt_m);
  return c;
}

}  // namespace fc
