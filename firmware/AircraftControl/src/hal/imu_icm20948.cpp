#include "imu_icm20948.h"

#include "bus.h"

namespace hal {

namespace {
const uint8_t REG_BANK_SEL = 0x7F;
// bank 0
const uint8_t B0_WHO_AM_I = 0x00;       // 0xEA
const uint8_t B0_USER_CTRL = 0x03;
const uint8_t B0_PWR_MGMT_1 = 0x06;
const uint8_t B0_PWR_MGMT_2 = 0x07;
const uint8_t B0_INT_PIN_CFG = 0x0F;    // bit1 BYPASS_EN
const uint8_t B0_ACCEL_XOUT_H = 0x2D;   // accel xyz, gyro xyz, big endian
// bank 2
const uint8_t B2_GYRO_SMPLRT_DIV = 0x00;
const uint8_t B2_GYRO_CONFIG_1 = 0x01;
const uint8_t B2_ACCEL_SMPLRT_DIV_2 = 0x11;
const uint8_t B2_ACCEL_CONFIG = 0x14;
// AK09916
const uint8_t AK_ADDR = 0x0C;
const uint8_t AK_WIA2 = 0x01;           // 0x09
const uint8_t AK_ST1 = 0x10;            // bit0 DRDY
const uint8_t AK_HXL = 0x11;            // x,y,z little endian, then TMPS, ST2
const uint8_t AK_CNTL2 = 0x31;
const uint8_t AK_CNTL3 = 0x32;
const float kAccelScale = 9.80665f / 2048.0f;          // +/-16 g
const float kGyroScale = 0.01745329f / 16.4f;          // +/-2000 dps
const float kMagScale = 0.0015f;                       // 0.15 uT/LSB -> gauss
}  // namespace

bool ImuIcm20948::bank(uint8_t b) {
  if (b == curBank_) return true;
  if (!i2cWrite(addr_, REG_BANK_SEL, b << 4)) return false;
  curBank_ = b;
  return true;
}

bool ImuIcm20948::begin(const AxisMap& axes, uint8_t addr) {
  axes_ = axes;
  addr_ = addr;
  ok_ = magOk_ = false;
  curBank_ = 0xFF;
  if (!i2cProbe(addr_)) {
    addr_ = (addr == 0x69) ? 0x68 : 0x69;
    if (!i2cProbe(addr_)) return false;
  }
  bank(0);
  i2cWrite(addr_, B0_PWR_MGMT_1, 0x80);  // reset
  delay(20);
  curBank_ = 0xFF;
  bank(0);
  if (!i2cRead(addr_, B0_WHO_AM_I, &whoAmI_, 1) || whoAmI_ != 0xEA) return false;
  i2cWrite(addr_, B0_PWR_MGMT_1, 0x01);  // wake, best clock
  delay(5);
  i2cWrite(addr_, B0_PWR_MGMT_2, 0x00);  // accel + gyro on
  i2cWrite(addr_, B0_USER_CTRL, 0x00);   // I2C master off ...
  i2cWrite(addr_, B0_INT_PIN_CFG, 0x02); // ... so the AK09916 is on our bus
  bank(2);
  i2cWrite(addr_, B2_GYRO_SMPLRT_DIV, 0);
  i2cWrite(addr_, B2_GYRO_CONFIG_1, (3 << 3) | (3 << 1) | 1);  // DLPF 51 Hz, 2000 dps
  i2cWrite(addr_, B2_ACCEL_SMPLRT_DIV_2, 0);
  i2cWrite(addr_, B2_ACCEL_CONFIG, (3 << 3) | (3 << 1) | 1);   // DLPF 50 Hz, 16 g
  bank(0);
  delay(10);
  ok_ = true;
  errors_ = 0;

  uint8_t wia = 0;
  if (i2cRead(AK_ADDR, AK_WIA2, &wia, 1) && wia == 0x09) {
    i2cWrite(AK_ADDR, AK_CNTL3, 0x01);  // reset
    delay(5);
    magOk_ = i2cWrite(AK_ADDR, AK_CNTL2, 0x08);  // continuous 100 Hz
  }
  return true;
}

bool ImuIcm20948::read(float gyro[3], float accel[3]) {
  uint8_t b[12];
  if (!bank(0) || !i2cRead(addr_, B0_ACCEL_XOUT_H, b, 12)) {
    curBank_ = 0xFF;
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  float a[3], g[3];
  for (int i = 0; i < 3; ++i) {
    a[i] = static_cast<int16_t>((b[2 * i] << 8) | b[2 * i + 1]) * kAccelScale;
    g[i] = static_cast<int16_t>((b[6 + 2 * i] << 8) | b[7 + 2 * i]) * kGyroScale;
  }
  // The chip reports +g on the axis pointing up; the flight core wants
  // specific force in body axes, which the axis map gives directly.
  applyAxisMap(axes_, a, accel);
  applyAxisMap(axes_, g, gyro);
  errors_ = 0;
  ok_ = true;
  return true;
}

bool ImuIcm20948::readMag(float mag[3]) {
  if (!magOk_ && magErrors_ == 0) return false;
  // ST1, HXL..HZH, TMPS, ST2 in one burst (0x10..0x18 are contiguous): one
  // I2C transaction instead of two. Reading ST2 releases the data lock.
  uint8_t r[9];
  if (!i2cRead(AK_ADDR, AK_ST1, r, 9)) {
    if (++magErrors_ > 10) magOk_ = false;
    return false;
  }
  if (!(r[0] & 0x01)) return false;  // DRDY: nothing new
  const uint8_t* b = r + 1;
  if (b[7] & 0x08) {  // HOFL: overflow
    if (++magErrors_ > 10) magOk_ = false;
    return false;
  }
  // AK09916 axes inside the ICM-20948: X same as the accelerometer, Y and Z
  // reversed. Convert to accelerometer axes, then to body axes.
  float m[3];
  m[0] = static_cast<int16_t>(b[0] | (b[1] << 8)) * kMagScale;
  m[1] = -static_cast<int16_t>(b[2] | (b[3] << 8)) * kMagScale;
  m[2] = -static_cast<int16_t>(b[4] | (b[5] << 8)) * kMagScale;
  applyAxisMap(axes_, m, mag);
  magErrors_ = 0;
  magOk_ = true;
  return true;
}

}  // namespace hal
