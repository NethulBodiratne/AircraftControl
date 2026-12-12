#include "mag_qmc5883l.h"

#include "bus.h"

namespace hal {

namespace {
// QMC5883L datasheet v1.0 (address 0x0D)
const uint8_t L_ADDR = 0x0D;
const uint8_t L_DATA = 0x00;       // X LSB, X MSB, Y.., Z.. (little endian)
const uint8_t L_STATUS = 0x06;     // bit0 DRDY, bit1 OVL
const uint8_t L_CTRL1 = 0x09;      // OSR | RNG | ODR | MODE
const uint8_t L_CTRL2 = 0x0A;      // bit7 soft reset
const uint8_t L_PERIOD = 0x0B;     // SET/RESET period, datasheet says 0x01
const uint8_t L_CHIP_ID = 0x0D;    // 0xFF
const float kLGaussPerLsb = 1.0f / 3000.0f;  // +/-8 G range

// QMC5883P datasheet (address 0x2C)
const uint8_t P_ADDR = 0x2C;
const uint8_t P_CHIP_ID = 0x00;    // 0x80
const uint8_t P_DATA = 0x01;       // X LSB, X MSB, Y.., Z.. (little endian)
const uint8_t P_STATUS = 0x09;     // bit0 DRDY, bit1 OVFL
const uint8_t P_CTRL1 = 0x0A;      // OSR2[7:6] OSR1[5:4] ODR[3:2] MODE[1:0]
const uint8_t P_CTRL2 = 0x0B;      // bit7 soft reset, RNG[3:2], SET/RESET[1:0]
const uint8_t P_AXIS = 0x29;       // axis signs; the datasheet's set-up writes 0x06
const float kPGaussPerLsb = 1.0f / 3750.0f;  // +/-8 G range
}  // namespace

bool MagQmc5883l::begin(const AxisMap& axes, TwoWire& wire) {
  axes_ = axes;
  w_ = &wire;
  ok_ = false;
  chip_ = NONE;
  if (beginL()) chip_ = QMC5883L;
  else if (beginP()) chip_ = QMC5883P;
  else return false;
  delay(15);
  ok_ = true;
  errors_ = 0;
  lastNewMs_ = millis();
  return true;
}

bool MagQmc5883l::beginL() {
  if (!i2cProbe(*w_, L_ADDR)) return false;
  i2cWrite(*w_, L_ADDR, L_CTRL2, 0x80);  // soft reset
  delay(5);
  uint8_t id = 0;
  if (!i2cRead(*w_, L_ADDR, L_CHIP_ID, &id, 1) || id != 0xFF) return false;
  i2cWrite(*w_, L_ADDR, L_PERIOD, 0x01);
  // OSR 512 (00), range 8 G (01), ODR 100 Hz (10), continuous (01)
  return i2cWrite(*w_, L_ADDR, L_CTRL1, (0 << 6) | (1 << 4) | (2 << 2) | 1);
}

bool MagQmc5883l::beginP() {
  if (!i2cProbe(*w_, P_ADDR)) return false;
  uint8_t id = 0;
  if (!i2cRead(*w_, P_ADDR, P_CHIP_ID, &id, 1) || id != 0x80) return false;
  i2cWrite(*w_, P_ADDR, P_CTRL2, 0x80);  // soft reset
  delay(5);
  // Datasheet set-up sequence: axis signs, then range 8 G with set/reset
  // on, then OSR2 8, OSR1 8, ODR 100 Hz, normal (continuous) mode.
  return i2cWrite(*w_, P_ADDR, P_AXIS, 0x06) &&
         i2cWrite(*w_, P_ADDR, P_CTRL2, (2 << 2) | 0) &&
         i2cWrite(*w_, P_ADDR, P_CTRL1, (3 << 6) | (0 << 4) | (2 << 2) | 1);
}

bool MagQmc5883l::read(float mag[3]) {
  if (chip_ == NONE) return false;
  const bool p = chip_ == QMC5883P;
  const uint8_t addr = p ? P_ADDR : L_ADDR;
  const uint32_t now = millis();
  uint8_t st = 0;
  if (!i2cRead(*w_, addr, p ? P_STATUS : L_STATUS, &st, 1)) {
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  if (!(st & 0x01)) {  // no new sample yet
    if (now - lastNewMs_ > 300) ok_ = false;
    return false;
  }
  uint8_t b[6];
  if (!i2cRead(*w_, addr, p ? P_DATA : L_DATA, b, 6) || (st & 0x02)) {  // bus error / overflow
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  const float scale = p ? kPGaussPerLsb : kLGaussPerLsb;
  float chip[3];
  for (int i = 0; i < 3; ++i)
    chip[i] = static_cast<int16_t>(b[2 * i] | (b[2 * i + 1] << 8)) * scale;
  applyAxisMap(axes_, chip, mag);
  errors_ = 0;
  ok_ = true;
  lastNewMs_ = now;
  return true;
}

}  // namespace hal
