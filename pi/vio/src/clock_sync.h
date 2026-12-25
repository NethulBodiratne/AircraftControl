// clock_sync.h - Maps the flight computer's microsecond clock onto the Pi's clock.
//
// Every IMU frame carries the flight-computer time it was sampled; the Pi notes when
// the frame arrived. arrival - sample = offset + delay, where the delay is
// at least the frame's time on the wire and grows with any scheduling
// hiccup. The smallest value over a sliding window is therefore the
// offset plus the shortest delay; subtracting the wire time leaves the
// offset to within ~0.1 ms. The two crystals drift apart by up to ~50 ppm,
// so the window slides (2 s) and old minima expire.
//
// Header-only and free of Linux calls so it is unit-tested on the PC.
#pragma once
#include <cstdint>
#include <deque>

namespace vio {

class ClockSync {
 public:
  explicit ClockSync(int64_t windowNs = 2000000000LL) : window_(windowNs) {}

  // Unwraps the flight computer's 32-bit microsecond counter (wraps every 71.6 min).
  int64_t unwrap(uint32_t fcUs) {
    if (have_) {
      const int32_t d = static_cast<int32_t>(fcUs - last32_);
      ext_ += d;
    } else {
      ext_ = fcUs;
      have_ = true;
    }
    last32_ = fcUs;
    return ext_;
  }

  // One IMU frame: its flight-computer sample time and when the Pi read it (ns, the
  // Pi's monotonic clock). wireNs = the frame's own transmission time.
  void add(uint32_t fcUs, int64_t piNs, int64_t wireNs) {
    const int64_t n = unwrap(fcUs) * 1000;
    const int64_t d = piNs - n - wireNs;
    // Monotonic deque of minima over the window.
    while (!q_.empty() && q_.back().d >= d) q_.pop_back();
    q_.push_back({piNs, d});
    while (!q_.empty() && piNs - q_.front().t > window_) q_.pop_front();
    offset_ = q_.front().d;
    ++count_;
  }

  bool valid() const { return count_ >= 50; }
  int64_t offsetNs() const { return offset_; }
  // flight-computer time (us, 32-bit as on the link) -> Pi time (ns).
  int64_t fcToPi(uint32_t fcUs) {
    // Unwrap relative to the latest sample without disturbing the state.
    const int32_t d = static_cast<int32_t>(fcUs - last32_);
    return (ext_ + d) * 1000 + offset_;
  }
  // Pi time (ns) -> flight-computer time (us, 32-bit).
  uint32_t piToFc(int64_t piNs) const {
    return static_cast<uint32_t>(static_cast<uint64_t>((piNs - offset_) / 1000));
  }

 private:
  struct E { int64_t t, d; };
  int64_t window_;
  std::deque<E> q_;
  int64_t offset_ = 0;
  int64_t ext_ = 0;
  uint32_t last32_ = 0;
  bool have_ = false;
  long count_ = 0;
};

}  // namespace vio
