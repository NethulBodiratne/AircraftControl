// ftm_reach.h - How far FTM ranging to the ground dongle reaches, learned
// again on every flight.
//
// It starts at ftm_reach_m (the bench value). Three sessions in a row that
// fail in the air while the link itself is fine (the dongle heard in the
// last 0.5 s, not in long-range mode, no width change) mean ranging gives
// out closer than that: the reach becomes the last good range x 1.1, never
// under 40 m. Each success beyond 90 % of the reach raises it by 10 %, up to
// ftm_reach_m again. No success for 5 s with failures since (sessions are
// being tried) means the plane is out of reach now.
//
// Plain C++, no allocation; unit-tested in tests/test_main.cpp.
#ifndef FC_FTM_REACH_H
#define FC_FTM_REACH_H

#include <stdint.h>

namespace fc {

struct FtmReach {
  static constexpr float kFloorM = 40.0f;
  float reach = 150.0f;
  float lastGood = 0.0f;    // m, slant range of the last successful session (0 = none)
  uint32_t lastOkMs = 0;
  uint8_t fails = 0;        // countable failures in a row
  bool failSinceOk = false;
  bool any = false;         // a session succeeded this flight (there is a dongle)

  void reset(float param) {
    reach = param;
    lastGood = 0.0f;
    lastOkMs = 0;
    fails = 0;
    failSinceOk = false;
    any = false;
  }
  // One finished session. countable: a failure that says something about
  // the distance (link fine, in the air). Returns true when the reach shrank.
  bool session(uint32_t nowMs, bool ok, float range, bool countable, float param) {
    if (reach > param) reach = param;
    if (ok) {
      any = true;
      fails = 0;
      failSinceOk = false;
      lastGood = range;
      lastOkMs = nowMs ? nowMs : 1;
      if (range > 0.9f * reach && reach < param) reach = reach * 1.1f < param ? reach * 1.1f : param;
      return false;
    }
    if (!countable) return false;
    failSinceOk = true;
    if (++fails < 3) return false;
    fails = 0;
    if (lastGood <= 0.0f) return false;
    float r = 1.1f * lastGood;
    if (r < kFloorM) r = kFloorM;
    if (r >= reach) return false;
    reach = r;
    return true;
  }
  // The last good range, if no older than 5 s.
  bool fresh(uint32_t nowMs, float* r) const {
    if (!lastOkMs || nowMs - lastOkMs > 5000u) return false;
    *r = lastGood;
    return true;
  }
  // Out of reach: sessions are failing and none has succeeded for 5 s.
  bool out(uint32_t nowMs) const { return any && failSinceOk && nowMs - lastOkMs > 5000u; }
};

}  // namespace fc

#endif  // FC_FTM_REACH_H
