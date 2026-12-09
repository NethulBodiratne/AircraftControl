// mag_qmc5883l.h - QST QMC5883L magnetometer (I2C 0x0D), the boom compass.
// Continuous mode, 100 Hz, +/-8 gauss, oversampling 512. Returns raw gauss in
// body axes; offsets, scale and current compensation are applied by the
// flight core (sensor_manager). Beware: many cheap "HMC5883L/QMC5883L"
// boards now carry a QMC5883P (address 0x2C) - begin() reports which.
#ifndef HAL_MAG_QMC5883L_H
#define HAL_MAG_QMC5883L_H

#include <Arduino.h>
#include "orient.h"

namespace hal {

class MagQmc5883l {
 public:
  bool begin(const AxisMap& axes, uint8_t addr = 0x0D);
  // True when a new sample was read (gauss, body axes).
  bool read(float mag[3]);
  bool ok() const { return ok_; }
  bool foundP() const { return foundP_; }  // a QMC5883P answered instead

 private:
  AxisMap axes_ = {{1, -2, -3}};
  uint8_t addr_ = 0x0D;
  bool ok_ = false, foundP_ = false;
  uint8_t errors_ = 0;
};

}  // namespace hal

#endif  // HAL_MAG_QMC5883L_H
