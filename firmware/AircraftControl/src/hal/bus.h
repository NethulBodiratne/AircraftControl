// bus.h - Tiny I2C / SPI register helpers shared by the sensor drivers.
#ifndef HAL_BUS_H
#define HAL_BUS_H

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

namespace hal {

inline bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

inline bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; ++i) buf[i] = Wire.read();
  return true;
}

// Plain read without a register address (some devices just stream data).
inline bool i2cReadRaw(uint8_t addr, uint8_t* buf, uint8_t len) {
  if (Wire.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; ++i) buf[i] = Wire.read();
  return true;
}

inline bool i2cProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

}  // namespace hal

#endif  // HAL_BUS_H
