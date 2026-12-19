// rangefinder_vl53l1x.h - ST VL53L1X time-of-flight laser rangefinder, I2C
// address 0x29. A ~$5-15 alternative to the TF-Luna for the landing flare.
//
// Run in SHORT distance mode: about 1.3 m in strong ambient light (the
// datasheet's 200 kcps/SPAD case), up to 4 m in the dark, minimum ~4 cm (no
// blind zone). That covers the flare, which starts at 1-1.5 m. Above that
// the reading reports "out of limits" and the flight code uses the
// barometer, exactly as with the TF-Luna in bright sun. 27 deg field of view.
//
// Register sequence from ST's VL53L1X Ultra Lite Driver (ULD, BSD-3-Clause,
// (c) 2018 STMicroelectronics): default configuration, short mode, 33 ms
// timing budget.
#ifndef HAL_RANGEFINDER_VL53L1X_H
#define HAL_RANGEFINDER_VL53L1X_H

#include <Arduino.h>

namespace hal {

class RangefinderVl53l1x {
 public:
  bool begin(uint8_t addr = 0x29);
  // distanceM: metres. inLimits: true if the range status is "valid".
  // True only when a new measurement was read; ok() turns false when none
  // has arrived for about 3 measurement periods.
  bool read(float* distanceM, bool* inLimits);
  bool ok() const { return ok_; }
  // Measurements per second (inter-measurement period; 1..40 Hz; above 25 Hz
  // the timing budget drops from 33 to 20 ms).
  bool setFrameRate(uint16_t hz);
  // Stop / restart ranging (high in cruise it sees nothing and draws
  // 15-20 mA while ranging). Paused, read() returns false and ok() keeps
  // its value; the flight core is told through range_paused.
  bool pause();
  bool resume();
  bool paused() const { return paused_; }
  // When the next measurement should be ready (millis): read() is only worth
  // calling from then on. A failed sensor is retried every 50 ms.
  uint32_t nextDueMs() const { return ok_ ? lastNewMs_ + periodMs_ - 2u : lastPollMs_ + 50u; }

 private:
  bool wr8(uint16_t reg, uint8_t v);
  bool wr16(uint16_t reg, uint16_t v);
  bool wr32(uint16_t reg, uint32_t v);
  bool rd(uint16_t reg, uint8_t* buf, uint8_t len);
  uint8_t addr_ = 0x29;
  bool ok_ = false;
  bool fastBudget_ = false;  // 20 ms timing budget in use (else 33 ms)
  uint8_t errors_ = 0;
  uint16_t lastMm_ = 0;
  bool lastIn_ = false;
  uint16_t periodMs_ = 40;
  uint32_t lastNewMs_ = 0;
  uint32_t lastPollMs_ = 0;
  uint8_t pol_ = 1;      // data-ready level of GPIO1 (fixed at start-up)
  bool paused_ = false;
};

}  // namespace hal

#endif  // HAL_RANGEFINDER_VL53L1X_H
