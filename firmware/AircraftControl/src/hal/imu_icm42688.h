// imu_icm42688.h - TDK InvenSense ICM-42688-P driver (SPI or I2C).
//
// Configuration: gyro +/-2000 dps, accel +/-16 g, both 1 kHz output data rate
// in low-noise mode, with the on-chip UI filters set to ~50 Hz (gyro) and
// ~25 Hz (accel) to reject propeller vibration before it reaches the flight
// code. Register values follow datasheet DS-000347 rev 1.8; the "sensors"
// console command prints WHO_AM_I and live data for bench verification.
#ifndef HAL_IMU_ICM42688_H
#define HAL_IMU_ICM42688_H

#include <Arduino.h>

namespace hal {

class ImuIcm42688 {
 public:
  // csPin >= 0 selects SPI, otherwise I2C at i2cAddr.
  bool begin(int csPin, uint8_t i2cAddr = 0x68);
  // Reads the newest sample. Returns false on a bus error / bad data.
  // gyro in rad/s and accel in m/s^2, both already rotated to body FRD.
  bool read(float gyro[3], float accel[3]);
  uint8_t whoAmI() const { return whoAmI_; }
  bool ok() const { return ok_; }

 private:
  bool writeReg(uint8_t reg, uint8_t val);
  bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len);
  int cs_ = -1;
  uint8_t addr_ = 0x68;
  uint8_t whoAmI_ = 0;
  bool ok_ = false;
  uint8_t errors_ = 0;
};

}  // namespace hal

#endif  // HAL_IMU_ICM42688_H
