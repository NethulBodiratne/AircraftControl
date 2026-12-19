// rangefinder_tfluna.h - Benewake TF-Luna lidar in I2C mode (address 0x10).
//
// Wire pin 5 of the TF-Luna to GND to select I2C mode (see docs/wiring.md).
// Range 0.2 - 8 m; readings with low signal strength are flagged invalid.
// Outdoors in bright sun the usable range shrinks - the flight code treats
// the rangefinder as optional and falls back to the barometer.
#ifndef HAL_RANGEFINDER_TFLUNA_H
#define HAL_RANGEFINDER_TFLUNA_H

#include <Arduino.h>

namespace hal {

class RangefinderTfLuna {
 public:
  bool begin(uint8_t addr = 0x10);
  // distanceM: metres. inLimits: true if strength and distance are valid.
  bool read(float* distanceM, bool* inLimits);
  bool ok() const { return ok_; }
  // Measurement rate (TF-Luna registers 0x26/0x27, frames per second).
  // Fewer laser frames = less power; used to idle on the ground.
  bool setFrameRate(uint16_t hz);

 private:
  uint8_t addr_ = 0x10;
  bool ok_ = false;
  uint8_t errors_ = 0;
};

}  // namespace hal

#endif  // HAL_RANGEFINDER_TFLUNA_H
