// baro_bmp581.h - Bosch BMP581 barometer (I2C, address 0x47 or 0x46).
// Normal mode, ~50 Hz, pressure OSR x8, temperature OSR x2, light IIR.
#ifndef HAL_BARO_BMP581_H
#define HAL_BARO_BMP581_H

#include <Arduino.h>

namespace hal {

class BaroBmp581 {
 public:
  bool begin(uint8_t addr = 0x47);
  // Returns true when a plausible sample was read.
  bool read(float* pressurePa, float* tempC);
  bool ok() const { return ok_; }
  uint8_t chipId() const { return chipId_; }

 private:
  uint8_t addr_ = 0x47;
  uint8_t chipId_ = 0;
  bool ok_ = false;
  uint8_t errors_ = 0;
};

}  // namespace hal

#endif  // HAL_BARO_BMP581_H
