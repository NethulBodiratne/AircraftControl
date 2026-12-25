// mag_qmc5883l.h - QST QMC5883L (I2C 0x0D) or QMC5883P (I2C 0x2C)
// magnetometer, the boom compass. Boards sold as "GY-271 QMC5883L" often
// carry the newer QMC5883P, which has a different register map; begin()
// finds whichever is fitted. Both run continuously at 100 Hz, +/-8 gauss.
// Returns raw gauss in body axes; offsets, scale and current compensation
// are applied by the flight core (sensor_manager).
//
// The compass may sit on its own I2C bus (the boom lead is long and is the
// most likely part of the wiring to fail): pass Wire1 to begin().
#ifndef HAL_MAG_QMC5883L_H
#define HAL_MAG_QMC5883L_H

#include <Arduino.h>
#include <Wire.h>

#include "orient.h"

namespace hal {

class MagQmc5883l {
 public:
  enum Chip : uint8_t { NONE = 0, QMC5883L = 1, QMC5883P = 2 };
  bool begin(const AxisMap& axes, TwoWire& wire = Wire);
  // True when a new sample was read (the chip's data-ready flag), gauss in
  // body axes. ok() turns false after 10 failed reads or no new sample for
  // 300 ms.
  bool read(float mag[3]);
  bool ok() const { return ok_; }
  Chip chip() const { return chip_; }
  const char* name() const { return chip_ == QMC5883L ? "QMC5883L" : chip_ == QMC5883P ? "QMC5883P" : "-"; }

 private:
  bool beginL();
  bool beginP();
  AxisMap axes_ = {{1, -2, -3}};
  TwoWire* w_ = &Wire;
  Chip chip_ = NONE;
  bool ok_ = false;
  uint8_t errors_ = 0;
  uint32_t lastNewMs_ = 0;
};

}  // namespace hal

#endif  // HAL_MAG_QMC5883L_H
