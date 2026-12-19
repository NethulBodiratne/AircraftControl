// power_ina226.h - TI INA226 current / voltage monitor on I2C (0x40).
// One ~US$3 module replaces both the Hall current sensor on A6 and the
// battery divider on A0: it measures the pack voltage (0-36 V, 1.25 mV)
// and the current through its shunt (2.5 uV steps). Put it in the battery
// + lead before the fuse; on the cheap "20 A" modules solder the battery
// wires straight to the shunt pads, not through the screw terminals.
// Shunt resistance: parameter ina_shunt_mohm (read the marking: R002 = 2,
// R010 = 10; R100 = 100 mOhm only measures 0.8 A - swap it).
#ifndef HAL_POWER_INA226_H
#define HAL_POWER_INA226_H

#include <Arduino.h>

namespace hal {

class PowerIna226 {
 public:
  bool begin(uint8_t addr = 0x40);
  // volts: bus (pack) voltage. shuntV: voltage across the shunt (signed).
  // True only for a new conversion (the chip's conversion-ready flag).
  bool read(float* volts, float* shuntV);
  bool ok() const { return ok_; }

 private:
  bool rd16(uint8_t reg, uint16_t* v);
  uint8_t addr_ = 0x40;
  bool ok_ = false;
  uint8_t errors_ = 0;
  uint32_t lastNewMs_ = 0;
};

}  // namespace hal

#endif  // HAL_POWER_INA226_H
