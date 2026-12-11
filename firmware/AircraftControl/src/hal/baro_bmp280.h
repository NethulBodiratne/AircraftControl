// baro_bmp280.h - Bosch BMP280 (I2C 0x76/0x77): the pitot barometer.
// Its port is connected to the pitot tube, so it reads total pressure; the
// flight core subtracts the static barometer to get airspeed (as_src = 1)
// and can fall back on it for altitude if the static barometer fails.
// Normal mode, pressure x16, temperature x2, IIR 4, ~26 Hz.
#ifndef HAL_BARO_BMP280_H
#define HAL_BARO_BMP280_H

#include <Arduino.h>

namespace hal {

class BaroBmp280 {
 public:
  bool begin(uint8_t addr = 0x76);
  bool read(float* pressurePa, float* tempC);
  bool ok() const { return ok_; }

 private:
  uint8_t addr_ = 0x76;
  bool ok_ = false;
  uint8_t errors_ = 0;
  uint16_t T1_, P1_;
  int16_t T2_, T3_, P2_, P3_, P4_, P5_, P6_, P7_, P8_, P9_;
};

}  // namespace hal

#endif  // HAL_BARO_BMP280_H
