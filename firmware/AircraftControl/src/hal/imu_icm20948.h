// imu_icm20948.h - TDK ICM-20948 9-axis IMU on I2C: the BACKUP IMU and the
// backup magnetometer (its built-in AK09916).
//
// Deliberately a different chip from the main ICM-42688-P (SPI): a design
// fault, a bad batch or a bus problem cannot take both out at once.
// Gyro +/-2000 dps, accel +/-16 g, ~1.1 kHz with the on-chip low-pass at
// ~51 Hz (gyro) / ~50 Hz (accel). The AK09916 is reached with I2C bypass
// (address 0x0C), continuous 100 Hz. Register values from datasheet
// DS-000189 rev 1.3; verify with the "sensors" console command.
#ifndef HAL_IMU_ICM20948_H
#define HAL_IMU_ICM20948_H

#include <Arduino.h>
#include "orient.h"

namespace hal {

class ImuIcm20948 {
 public:
  bool begin(const AxisMap& axes, uint8_t addr = 0x69);
  bool read(float gyro[3], float accel[3]);   // rad/s, m/s^2, body axes
  bool readMag(float mag[3]);                  // gauss, body axes; true if new
  bool ok() const { return ok_; }
  bool magOk() const { return magOk_; }
  uint8_t whoAmI() const { return whoAmI_; }

 private:
  bool bank(uint8_t b);
  AxisMap axes_ = {{1, -2, -3}};
  uint8_t addr_ = 0x69;
  uint8_t whoAmI_ = 0;
  uint8_t curBank_ = 0xFF;
  bool ok_ = false, magOk_ = false;
  uint8_t errors_ = 0, magErrors_ = 0;
};

}  // namespace hal

#endif  // HAL_IMU_ICM20948_H
