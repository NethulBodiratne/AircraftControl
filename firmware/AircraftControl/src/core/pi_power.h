// pi_power.h - When the Pi has power, and how it is switched off.
//
// Pure logic (no Arduino), unit-tested on the PC; app.cpp drives the load
// switch and the UART from it.
//
//   * ON while anything runs (arming, flying), for idleOffS after that, and
//     for holdS after a wake (mission chosen, "prepare").
//   * Going off: the Pi is asked to shut down (STATE vio_req VIO_SHUTDOWN),
//     answers with HEALTH_MODE_POWEROFF, stops talking, and gets kHaltMs to
//     unmount its card; then the power is cut. A Pi that never answers is
//     cut after kNoAckMs, one that keeps talking after kMaxStopMs.
//   * A wake during the shutdown waits for the cut, then powers up again.
#ifndef FC_PI_POWER_H
#define FC_PI_POWER_H

#include <stdint.h>

namespace fc {

class PiPower {
 public:
  enum State : uint8_t { OFF = 0, ON = 1, STOPPING = 2 };
  static const uint32_t kHaltMs = 8000;     // silent this long after its answer: halted
  static const uint32_t kNoAckMs = 10000;   // no answer (old program, hung): cut
  static const uint32_t kMaxStopMs = 30000; // answered but never stopped: cut
  static const uint32_t kMinOffMs = 1000;   // let the 5 V rail fall before power-up

  // The Pi is powered from boot, like any start of the idle period.
  void begin(uint32_t nowMs) { state_ = ON; sinceMs_ = idleMs_ = nowMs; hold_ = offNow_ = false; }

  // A mission was chosen or "prepare" pressed: keep it on for holdS.
  void wake(uint32_t nowMs, float holdS) {
    hold_ = holdS > 0.0f;
    holdMs_ = nowMs;
    holdLenMs_ = static_cast<uint32_t>(holdS * 1000.0f);
    offNow_ = false;
  }
  // Console "pi off": shut down now (ignored while anything runs).
  void requestOff() { hold_ = false; offNow_ = true; }

  // Every cycle. active: something runs (never off). flying: armed.
  // healthAgeMs: since the last HEALTH, 0xFFFFFFFF = never.
  // ack: the last HEALTH said it is powering off.
  void update(uint32_t nowMs, bool active, bool armed, float idleOffS, uint32_t healthAgeMs, bool ack) {
    if (armed) hold_ = false;  // the wait for this flight is over
    if (active) { idleMs_ = nowMs; offNow_ = false; }
    if (hold_ && nowMs - holdMs_ >= holdLenMs_) hold_ = false;
    const bool idleDone = idleOffS > 0.5f && nowMs - idleMs_ > static_cast<uint32_t>(idleOffS * 1000.0f);
    const bool want = active || hold_ || !(offNow_ || idleDone);
    switch (state_) {
      case ON:
        if (!want) {
          state_ = STOPPING;
          sinceMs_ = nowMs;
          acked_ = false;
        }
        break;
      case STOPPING: {
        const uint32_t t = nowMs - sinceMs_;
        // Only an answer newer than the request counts.
        if (ack && healthAgeMs < t) acked_ = true;
        if ((acked_ && healthAgeMs >= kHaltMs) || (!acked_ && t >= kNoAckMs) || t >= kMaxStopMs) {
          state_ = OFF;
          sinceMs_ = nowMs;
        }
        break;
      }
      case OFF:
        // Only a wake or something running powers it up, not the idle timer.
        if ((active || hold_) && nowMs - sinceMs_ >= kMinOffMs) {
          state_ = ON;
          sinceMs_ = idleMs_ = nowMs;
        }
        break;
    }
  }

  State state() const { return state_; }
  bool powered() const { return state_ != OFF; }
  bool stopping() const { return state_ == STOPPING; }
  // Seconds the wake still keeps it on (0 = no hold).
  uint32_t holdLeftS(uint32_t nowMs) const { return hold_ ? (holdLenMs_ - (nowMs - holdMs_)) / 1000u : 0u; }

 private:
  State state_ = ON;
  uint32_t sinceMs_ = 0, idleMs_ = 0, holdMs_ = 0, holdLenMs_ = 0;
  bool hold_ = false, offNow_ = false, acked_ = false;
};

}  // namespace fc

#endif  // FC_PI_POWER_H
