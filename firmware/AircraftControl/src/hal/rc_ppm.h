// rc_ppm.h - RC receiver PPM (CPPM) decoder on one interrupt pin.
// Channel order expected: 1 roll, 2 pitch, 3 throttle, 4 yaw, 5 mode switch
// (> 1700 us = MANUAL / pilot override), 6 aux. Most receivers can output
// PPM on one pin; set it in the receiver's options.
#ifndef HAL_RC_PPM_H
#define HAL_RC_PPM_H

#include <Arduino.h>

namespace hal {

class RcPpm {
 public:
  void begin(int pin);
  // Copies the latest channels; returns true while frames are arriving.
  bool read(uint16_t* channels, uint8_t count);

 private:
  int pin_ = -1;
};

}  // namespace hal

#endif  // HAL_RC_PPM_H
