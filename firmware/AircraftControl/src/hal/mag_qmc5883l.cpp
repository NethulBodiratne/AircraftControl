#include "mag_qmc5883l.h"

#include "bus.h"

namespace hal {

namespace {
// QMC5883L datasheet v1.0
const uint8_t REG_DATA = 0x00;     // X LSB, X MSB, Y.., Z.. (little endian)
const uint8_t REG_STATUS = 0x06;   // bit0 DRDY, bit1 OVL
const uint8_t REG_CTRL1 = 0x09;    // OSR | RNG | ODR | MODE
const uint8_t REG_CTRL2 = 0x0A;    // bit7 soft reset
const uint8_t REG_PERIOD = 0x0B;   // SET/RESET period, datasheet says 0x01
const uint8_t REG_CHIP_ID = 0x0D;  // 0xFF
const float kGaussPerLsb = 1.0f / 3000.0f;  // +/-8 G range
}  // namespace

bool MagQmc5883l::begin(const AxisMap& axes, uint8_t addr) {
  axes_ = axes;
  addr_ = addr;
  ok_ = false;
  foundP_ = i2cProbe(0x2C);
  if (!i2cProbe(addr_)) return false;
  i2cWrite(addr_, REG_CTRL2, 0x80);  // soft reset
  delay(5);
  uint8_t id = 0;
  if (!i2cRead(addr_, REG_CHIP_ID, &id, 1) || id != 0xFF) return false;
  i2cWrite(addr_, REG_PERIOD, 0x01);
  // OSR 512 (00), range 8 G (01), ODR 100 Hz (10), continuous (01)
  if (!i2cWrite(addr_, REG_CTRL1, (0 << 6) | (1 << 4) | (2 << 2) | 1)) return false;
  delay(15);
  ok_ = true;
  errors_ = 0;
  return true;
}

bool MagQmc5883l::read(float mag[3]) {
  uint8_t st = 0;
  if (!i2cRead(addr_, REG_STATUS, &st, 1)) {
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  if (!(st & 0x01)) return false;  // no new sample yet
  uint8_t b[6];
  if (!i2cRead(addr_, REG_DATA, b, 6) || (st & 0x02)) {  // bus error / overflow
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  float chip[3];
  for (int i = 0; i < 3; ++i)
    chip[i] = static_cast<int16_t>(b[2 * i] | (b[2 * i + 1] << 8)) * kGaussPerLsb;
  applyAxisMap(axes_, chip, mag);
  errors_ = 0;
  ok_ = true;
  return true;
}

}  // namespace hal
