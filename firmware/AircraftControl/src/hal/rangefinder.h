// rangefinder.h - whichever downward rangefinder is fitted: the TF-Luna
// lidar (0x10, 0.2-8 m) or the cheaper VL53L1X time-of-flight sensor
// (0x29, ~0.04-1.3 m in sunlight). Found at start-up; both are optional.
#ifndef HAL_RANGEFINDER_H
#define HAL_RANGEFINDER_H

#include "rangefinder_tfluna.h"
#include "rangefinder_vl53l1x.h"

namespace hal {

class Rangefinder {
 public:
  enum Type : uint8_t { NONE = 0, TFLUNA = 1, VL53L1X = 2 };
  bool begin() {
    if (luna_.begin()) type_ = TFLUNA;
    else if (tof_.begin()) type_ = VL53L1X;
    else type_ = NONE;
    return type_ != NONE;
  }
  bool read(float* d, bool* in) {
    lastPollMs_ = millis();
    return type_ == TFLUNA ? luna_.read(d, in) : type_ == VL53L1X ? tof_.read(d, in) : false;
  }
  // Pausing is done for the VL53L1X only (the TF-Luna keeps ranging).
  bool pause() { return type_ == VL53L1X && tof_.pause(); }
  bool resume() { return type_ != VL53L1X || tof_.resume(); }
  bool paused() const { return type_ == VL53L1X && tof_.paused(); }
  // When a read is next worth doing: the VL53L1X knows its sample period;
  // the TF-Luna is polled at 100 Hz as before.
  uint32_t nextDueMs() const { return type_ == VL53L1X ? tof_.nextDueMs() : lastPollMs_ + 10u; }
  bool ok() const {
    return type_ == TFLUNA ? luna_.ok() : type_ == VL53L1X ? tof_.ok() : false;
  }
  bool setFrameRate(uint16_t hz) {
    return type_ == TFLUNA ? luna_.setFrameRate(hz) : type_ == VL53L1X ? tof_.setFrameRate(hz) : false;
  }
  Type type() const { return type_; }
  const char* name() const { return type_ == TFLUNA ? "TF-Luna" : type_ == VL53L1X ? "VL53L1X" : "-"; }

 private:
  RangefinderTfLuna luna_;
  RangefinderVl53l1x tof_;
  Type type_ = NONE;
  uint32_t lastPollMs_ = 0;
};

}  // namespace hal

#endif  // HAL_RANGEFINDER_H
