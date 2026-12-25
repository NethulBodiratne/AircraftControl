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
  // pins: kMaxServos entries (order AIL_L, AIL_R, ELEV, RUD, ESC). A pin
  // of -1 stays silent (no pulses) until attach() - used for the ESC, which
  // must not see any pulse before the parameters say what "off" is (a
  // bidirectional ESC reads 1000 us as full reverse).
  void begin(const int8_t pins[kMaxServos], const uint16_t initialUs[kMaxServos]);
  // Start pulses on one channel (after begin()).
  void attach(uint8_t ch, int8_t pin, uint16_t us);
  void write(uint8_t ch, uint16_t us);
  uint16_t lastUs(uint8_t ch) const { return us_[ch]; }

 private:
  int8_t pins_[kMaxServos];
  uint16_t us_[kMaxServos];
};

#if defined(ARDUINO_ARCH_ESP32)
// One extra 50 Hz output (retractable landing gear) on its own LEDC channel.
class SingleServo {
 public:
  void begin(int8_t pin, uint16_t initialUs);
  void write(uint16_t us);
 private:
  int8_t pin_ = -1;
};
#endif

}  // namespace hal

#endif  // HAL_SERVO_OUT_H
