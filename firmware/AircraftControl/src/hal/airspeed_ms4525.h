// airspeed_ms4525.h - TE MS4525DO differential pressure sensor (I2C 0x28),
// the common "pitot tube airspeed module". Optional: the flight code works
// without it (it then flies open-loop throttle and assumes cruise speed).
// Assumes the 001PD (+/-1 psi, output type A) variant used by most modules.
#ifndef HAL_AIRSPEED_MS4525_H
#define HAL_AIRSPEED_MS4525_H

#include <Arduino.h>

namespace hal {

class AirspeedMs4525 {
 public:
  bool begin(uint8_t addr = 0x28);
  // Differential pressure in Pa with the zero offset removed.
  bool read(float* diffPressurePa);
  // Average readings for a moment with no wind over the pitot to find the
  // zero offset (call while the aircraft is calibrating, motor off).
  void accumulateZero(float rawPa);
  void finishZero();
  bool ok() const { return ok_; }
  float lastRawPa() const { return lastRaw_; }

 private:
  uint8_t addr_ = 0x28;
  bool ok_ = false;
  uint8_t errors_ = 0;
  float offset_ = 0.0f;
  float zeroSum_ = 0.0f;
  uint16_t zeroCount_ = 0;
  float lastRaw_ = 0.0f;
};

}  // namespace hal

#endif  // HAL_AIRSPEED_MS4525_H
