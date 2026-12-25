#include "power_ina226.h"

#include <Wire.h>

#include "bus.h"

namespace hal {

namespace {
const uint8_t REG_CONFIG = 0x00;
const uint8_t REG_SHUNT = 0x01;   // 2.5 uV per bit, signed
const uint8_t REG_BUS = 0x02;     // 1.25 mV per bit
const uint8_t REG_MASK = 0x06;    // Mask/Enable: bit 3 CVRF = conversion ready (cleared on read)
const uint8_t REG_MANUF_ID = 0xFE;  // 0x5449 "TI"
// 16 averages, 1.1 ms conversions, shunt and bus continuous: a fresh
// averaged reading every ~35 ms, 0.33 mA.
const uint16_t kConfig = 0x4527;
}  // namespace

bool PowerIna226::rd16(uint8_t reg, uint16_t* v) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(addr_, static_cast<uint8_t>(2)) != 2) {
    busNote(Wire, false);
    return false;
  }
  const uint8_t hi = Wire.read(), lo = Wire.read();
  *v = static_cast<uint16_t>((hi << 8) | lo);
  busNote(Wire, true);
  return true;
}

bool PowerIna226::begin(uint8_t addr) {
  addr_ = addr;
  ok_ = false;
  errors_ = 0;
  uint16_t id = 0;
  if (!rd16(REG_MANUF_ID, &id) || id != 0x5449) return false;
  Wire.beginTransmission(addr_);
  Wire.write(REG_CONFIG);
  Wire.write(static_cast<uint8_t>(kConfig >> 8));
  Wire.write(static_cast<uint8_t>(kConfig & 0xFF));
  ok_ = Wire.endTransmission() == 0;
  lastNewMs_ = millis();
  return ok_;
}

// True only when a new averaged conversion is ready (CVRF), about every
// 35 ms; ok() turns false if none has come for 300 ms.
bool PowerIna226::read(float* volts, float* shuntV) {
  const uint32_t now = millis();
  uint16_t mask = 0;
  if (!rd16(REG_MASK, &mask)) {
    if (++errors_ > 20) ok_ = false;
    return false;
  }
  if (!(mask & 0x0008)) {
    if (now - lastNewMs_ > 300) ok_ = false;
    return false;
  }
  uint16_t sh, bus;
  if (!rd16(REG_SHUNT, &sh) || !rd16(REG_BUS, &bus)) {
    if (++errors_ > 20) ok_ = false;
    return false;
  }
  errors_ = 0;
  ok_ = true;
  lastNewMs_ = now;
  *shuntV = static_cast<int16_t>(sh) * 2.5e-6f;
  *volts = bus * 1.25e-3f;
  return true;
}

}  // namespace hal
