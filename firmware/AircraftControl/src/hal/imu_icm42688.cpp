#include "imu_icm42688.h"

#include "../board_config.h"
#include "bus.h"

namespace hal {

namespace {
// Bank 0 registers
const uint8_t REG_DEVICE_CONFIG = 0x11;
const uint8_t REG_ACCEL_DATA_X1 = 0x1F;  // accel X,Y,Z then gyro X,Y,Z (BE)
const uint8_t REG_PWR_MGMT0 = 0x4E;
const uint8_t REG_GYRO_CONFIG0 = 0x4F;
const uint8_t REG_ACCEL_CONFIG0 = 0x50;
const uint8_t REG_GYRO_ACCEL_CONFIG0 = 0x52;
const uint8_t REG_WHO_AM_I = 0x75;
const uint8_t REG_BANK_SEL = 0x76;
const uint8_t WHO_AM_I_VALUE = 0x47;

const float kGyroScale = (2000.0f / 32768.0f) * 0.0174532925f;  // rad/s/LSB
const float kAccelScale = (16.0f / 32768.0f) * 9.80665f;         // m/s^2/LSB

SPISettings spiSettings(8000000, MSBFIRST, SPI_MODE3);
}  // namespace

bool ImuIcm42688::writeReg(uint8_t reg, uint8_t val) {
  if (cs_ >= 0) {
    SPI.beginTransaction(spiSettings);
    digitalWrite(cs_, LOW);
    SPI.transfer(reg & 0x7F);
    SPI.transfer(val);
    digitalWrite(cs_, HIGH);
    SPI.endTransaction();
    return true;
  }
  return i2cWrite(addr_, reg, val);
}

bool ImuIcm42688::readRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  if (cs_ >= 0) {
    SPI.beginTransaction(spiSettings);
    digitalWrite(cs_, LOW);
    SPI.transfer(reg | 0x80);
    for (uint8_t i = 0; i < len; ++i) buf[i] = SPI.transfer(0);
    digitalWrite(cs_, HIGH);
    SPI.endTransaction();
    return true;
  }
  return i2cRead(addr_, reg, buf, len);
}

bool ImuIcm42688::begin(int csPin, uint8_t i2cAddr) {
  cs_ = csPin;
  addr_ = i2cAddr;
  if (cs_ >= 0) {
    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    SPI.begin();
  }
  writeReg(REG_BANK_SEL, 0);
  writeReg(REG_DEVICE_CONFIG, 0x01);  // soft reset
  delay(2);
  writeReg(REG_BANK_SEL, 0);
  uint8_t id = 0;
  readRegs(REG_WHO_AM_I, &id, 1);
  whoAmI_ = id;
  if (id != WHO_AM_I_VALUE) {
    ok_ = false;
    return false;
  }
  // FS = +/-2000 dps (000), ODR = 1 kHz (0110)
  writeReg(REG_GYRO_CONFIG0, (0 << 5) | 0x06);
  // FS = +/-16 g (000), ODR = 1 kHz (0110)
  writeReg(REG_ACCEL_CONFIG0, (0 << 5) | 0x06);
  // UI filter bandwidth: accel idx 7 (ODR/40 = 25 Hz), gyro idx 6 (50 Hz)
  writeReg(REG_GYRO_ACCEL_CONFIG0, (7 << 4) | 6);
  // Gyro + accel in low-noise mode. No register writes for 200 us after.
  writeReg(REG_PWR_MGMT0, 0x0F);
  delay(50);  // gyro start-up time
  ok_ = true;
  errors_ = 0;
  return true;
}

bool ImuIcm42688::read(float gyro[3], float accel[3]) {
  uint8_t b[12];
  if (!readRegs(REG_ACCEL_DATA_X1, b, 12)) {
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  int16_t raw[6];
  for (int i = 0; i < 6; ++i) {
    raw[i] = static_cast<int16_t>((static_cast<uint16_t>(b[2 * i]) << 8) |
                                  b[2 * i + 1]);
  }
  // -32768 is the chip's "no data" marker.
  if (raw[0] == -32768 || raw[3] == -32768) {
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  errors_ = 0;
  ok_ = true;
  const float ax = raw[0] * kAccelScale, ay = raw[1] * kAccelScale,
              az = raw[2] * kAccelScale;
  const float gx = raw[3] * kGyroScale, gy = raw[4] * kGyroScale,
              gz = raw[5] * kGyroScale;
  // Chip axes -> aircraft body FRD. The accelerometer reports +g on the axis
  // pointing UP, i.e. specific force, which is what the flight core expects.
#if IMU_ROTATION == IMU_ROT_NONE
  accel[0] = ax; accel[1] = ay; accel[2] = az;
  gyro[0] = gx;  gyro[1] = gy;  gyro[2] = gz;
#elif IMU_ROTATION == IMU_ROT_TOP_UP_X_FWD
  // chip X = forward, chip Y = left, chip Z = up
  accel[0] = ax; accel[1] = -ay; accel[2] = -az;
  gyro[0] = gx;  gyro[1] = -gy;  gyro[2] = -gz;
#elif IMU_ROTATION == IMU_ROT_TOP_UP_X_AFT
  // chip X = aft, chip Y = right, chip Z = up
  accel[0] = -ax; accel[1] = ay; accel[2] = -az;
  gyro[0] = -gx;  gyro[1] = gy;  gyro[2] = -gz;
#else
#error "unknown IMU_ROTATION"
#endif
  return true;
}

}  // namespace hal
