// pin_check.h - compile-time check that no two functions share a pin.
//
// Included once, from app.cpp. A clash stops the build with a message
// (static_assert: the Arduino pin names are C++ constants, which the
// preprocessor's #if cannot compare, so #error cannot see them).
// -1 means "not fitted" and never clashes.
#ifndef PIN_CHECK_H
#define PIN_CHECK_H

#include "board_config.h"

namespace pincheck {

#if (TELEM_UART == 1)
#define PC_TELEM_RX TELEM_RX_PIN
#define PC_TELEM_TX TELEM_TX_PIN
#else
#define PC_TELEM_RX -1
#define PC_TELEM_TX -1
#endif

// PIN_PPM may double as the Pi switch on purpose (the PPM input is then off).
constexpr int kPpm = (PIN_PI_POWER >= 0 && PIN_PI_POWER == PIN_PPM) ? -1 : static_cast<int>(PIN_PPM);

constexpr int kPins[] = {
    PIN_SERVO_AIL_L, PIN_SERVO_AIL_R, PIN_SERVO_ELEV, PIN_SERVO_RUD, PIN_ESC,
    PIN_GEAR_SERVO,  PIN_GEAR_FB,     PIN_ARM_SWITCH, PIN_STATUS_LED,
    PIN_BATTERY,     PIN_CURRENT,     PIN_MISSION_0,  PIN_MISSION_1, PIN_MISSION_2,
    PIN_PI_POWER,    kPpm,            IMU_CS_PIN,     PIN_I2C2_SDA,  PIN_I2C2_SCL,
    PC_TELEM_RX,     PC_TELEM_TX,     PIN_PI_TX,      PIN_PI_RX,
};
constexpr int kCount = sizeof(kPins) / sizeof(kPins[0]);

constexpr bool clash(int i, int j) {
  return i >= kCount ? false
         : j >= kCount ? clash(i + 1, i + 2)
         : ((kPins[i] >= 0 && kPins[i] == kPins[j]) || clash(i, j + 1));
}

static_assert(!(TELEM_UART == 1 && (PC_TELEM_RX == PIN_MISSION_2 || PC_TELEM_TX == PIN_MISSION_2 ||
                                     PC_TELEM_RX == PIN_GEAR_SERVO || PC_TELEM_TX == PIN_GEAR_SERVO) &&
                (PC_TELEM_RX >= 0 || PC_TELEM_TX >= 0)),
              "TELEM_UART 1 uses the board's RX/TX pins (D0/D1 on the Nano ESP32), which are the "
              "mission switch and the gear servo: define PIN_MISSION_2 -1 and PIN_GEAR_SERVO -1, "
              "or use Wi-Fi (TELEM_UART 2)");
static_assert(!clash(0, 1),
              "two functions share one pin - check the pin map in board_config.h "
              "(and any -D pin overrides)");

#undef PC_TELEM_RX
#undef PC_TELEM_TX

}  // namespace pincheck

#endif  // PIN_CHECK_H
