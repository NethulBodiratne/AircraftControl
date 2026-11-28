// servo_out.h - 50 Hz servo / ESC pulse outputs.
//   ESP32: hardware LEDC PWM (works with Arduino-ESP32 core 2.x and 3.x).
//   AVR  : Timer1 interrupt driver (like the Servo library, but tiny).
#ifndef HAL_SERVO_OUT_H
#define HAL_SERVO_OUT_H

#include <Arduino.h>

namespace hal {

const uint8_t kMaxServos = 5;

class ServoOut {
 public:
  // pins: kMaxServos entries (order AIL_L, AIL_R, ELEV, RUD, ESC).
  // initialUs: pulse to output immediately (ESC must see "motor off").
  void begin(const int8_t pins[kMaxServos], const uint16_t initialUs[kMaxServos]);
  void write(uint8_t ch, uint16_t us);
  uint16_t lastUs(uint8_t ch) const { return us_[ch]; }

 private:
  int8_t pins_[kMaxServos];
  uint16_t us_[kMaxServos];
};

}  // namespace hal

#endif  // HAL_SERVO_OUT_H
