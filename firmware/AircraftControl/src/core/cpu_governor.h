// cpu_governor.h - CPU clock in flight: 160 MHz, 240 MHz only while the loop
// really needs it. Pure logic, unit-tested on the PC.
//
// Judged on the time the CPU works, without the time it waits for the I2C
// sensors (a faster clock does not shorten that). One late cycle, such as a
// sensor timing out, is not a reason to speed up: it takes kOverruns in one
// second, or a sustained load.
#ifndef FC_CPU_GOVERNOR_H
#define FC_CPU_GOVERNOR_H

#include <stdint.h>

namespace fc {

class CpuGovernor {
 public:
  static constexpr float kUpPct = 50.0f;    // of the period, at 160 MHz
  static constexpr float kDownPct = 35.0f;  // the same, as it would be at 160 MHz
  static const int kOverruns = 3;
  static const uint32_t kOverrunWindowMs = 1000;
  static const uint32_t kDownHoldMs = 10000;

  void reset() { *this = CpuGovernor(); }

  // Once per cycle. Returns true when the clock should change.
  bool update(uint32_t nowMs, uint32_t busyUs, uint32_t periodUs) {
    const float pct = 100.0f * static_cast<float>(busyUs) / static_cast<float>(periodUs);
    pct_ += (pct - pct_) * 0.01f;
    if (busyUs > periodUs) {
      if (overruns_ == 0 || nowMs - overrunMs_ > kOverrunWindowMs) {
        overruns_ = 0;
        overrunMs_ = nowMs;
      }
      ++overruns_;
    }
    if (!boost_) {
      if (pct_ > kUpPct || overruns_ >= kOverruns) return change(nowMs, true);
      return false;
    }
    const bool calm = pct_ * 1.5f < kDownPct && (overruns_ == 0 || nowMs - overrunMs_ > kDownHoldMs);
    if (!calm) calmMs_ = nowMs;
    return nowMs - calmMs_ >= kDownHoldMs ? change(nowMs, false) : false;
  }

  bool boost() const { return boost_; }
  float busyPct() const { return pct_; }

 private:
  bool change(uint32_t nowMs, bool up) {
    boost_ = up;
    pct_ *= up ? 1.0f / 1.5f : 1.5f;  // the same work at the new clock
    overruns_ = 0;
    calmMs_ = nowMs;
    return true;
  }
  bool boost_ = false;
  float pct_ = 0.0f;
  int overruns_ = 0;
  uint32_t overrunMs_ = 0, calmMs_ = 0;
};

}  // namespace fc

#endif  // FC_CPU_GOVERNOR_H
