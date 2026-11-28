#include "baro_bmp581.h"

#include "bus.h"

namespace hal {

namespace {
// Register map, BMP581 datasheet (BST-BMP581-DS004)
const uint8_t REG_CHIP_ID = 0x01;      // 0x50 for BMP581
const uint8_t REG_TEMP_XLSB = 0x1D;    // temp XLSB, LSB, MSB, then press
const uint8_t REG_INT_STATUS = 0x27;   // bit4 = power-on reset complete
const uint8_t REG_STATUS = 0x28;       // bit1 = NVM ready, bit2 = NVM error
const uint8_t REG_DSP_IIR = 0x31;
const uint8_t REG_OSR_CONFIG = 0x36;
const uint8_t REG_ODR_CONFIG = 0x37;
const uint8_t REG_CMD = 0x7E;
const uint8_t CMD_SOFT_RESET = 0xB6;
}  // namespace

bool BaroBmp581::begin(uint8_t addr) {
  addr_ = addr;
  ok_ = false;
  if (!i2cProbe(addr_)) {
    // Try the other strap option before giving up.
    addr_ = (addr == 0x47) ? 0x46 : 0x47;
    if (!i2cProbe(addr_)) return false;
  }
  i2cWrite(addr_, REG_CMD, CMD_SOFT_RESET);
  delay(3);
  uint8_t v = 0;
  if (!i2cRead(addr_, REG_CHIP_ID, &v, 1)) return false;
  chipId_ = v;
  if (v != 0x50 && v != 0x51) return false;  // BMP581 / BMP580
  i2cRead(addr_, REG_INT_STATUS, &v, 1);      // clears the POR flag
  i2cRead(addr_, REG_STATUS, &v, 1);
  if (!(v & 0x02) || (v & 0x04)) return false;  // NVM not ready / error

  // Standby before changing configuration.
  i2cWrite(addr_, REG_ODR_CONFIG, 0x80);  // deep standby disabled, standby
  delay(3);
  // press_en=1, osr_p = x8 (3), osr_t = x2 (1)
  i2cWrite(addr_, REG_OSR_CONFIG, (1 << 6) | (3 << 3) | 1);
  // IIR: pressure coefficient 3, temperature coefficient 1
  i2cWrite(addr_, REG_DSP_IIR, (2 << 3) | 1);
  // deep_dis=1, ODR code 0x0F (50 Hz), power mode = normal (1)
  i2cWrite(addr_, REG_ODR_CONFIG, 0x80 | (0x0F << 2) | 0x01);
  delay(25);
  ok_ = true;
  errors_ = 0;
  return true;
}

bool BaroBmp581::read(float* pressurePa, float* tempC) {
  uint8_t b[6];
  if (!i2cRead(addr_, REG_TEMP_XLSB, b, 6)) {
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  const int32_t rawT = static_cast<int32_t>(
      (static_cast<uint32_t>(b[2]) << 24) | (static_cast<uint32_t>(b[1]) << 16) |
      (static_cast<uint32_t>(b[0]) << 8)) >> 8;  // sign-extend 24 bit
  const uint32_t rawP = (static_cast<uint32_t>(b[5]) << 16) |
                        (static_cast<uint32_t>(b[4]) << 8) | b[3];
  const float p = rawP / 64.0f;
  const float t = rawT / 65536.0f;
  if (p < 30000.0f || p > 120000.0f) {
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  errors_ = 0;
  ok_ = true;
  *pressurePa = p;
  *tempC = t;
  return true;
}

}  // namespace hal
