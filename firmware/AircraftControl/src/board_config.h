// board_config.h - Pin maps and hardware options for each supported board.
//
// The v1 aircraft flies on the ESP32-S3-DevKitC-1. Other boards also build:
//
//   * ESP32-S3-DevKitC-1 N16R8       <- the v1 aircraft (DEVKITC1_V1 below)
//   * Arduino Nano ESP32 (ESP32-S3)  <- the alternative (NANO_ESP32_V1)
//   * Seeed XIAO ESP32-S3            <- smallest (21 x 17.5 mm), fewer pins
//   * any ESP32 DevKit
//   * AVR boards with >= 64 KB flash (e.g. ATmega2560) - compile-tested;
//     no on-board flight log, no parameter names in the console.
//     NOTE: the classic Nano / Uno (ATmega328P) is TOO SMALL: the complete
//     autopilot with its safety logic needs ~55 KB of flash, the 328P has
//     30 KB. The Arduino Nano ESP32 has the same footprint and pin labels.
//   * other Arduino cores (Nano RP2040 Connect, Nano 33 BLE, Nano Every):
//     the code only uses standard Arduino APIs plus the Servo library there;
//     add a pin map below (not compile-tested in this repository).
//
// IMPORTANT: the ESP32 boards are 3.3 V only. All the recommended sensors
// are 3.3 V parts; on a 5 V classic Nano use breakouts with level shifters.
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <Arduino.h>

// ---------------------------------------------------------------------------
// Build profile: NANO_ESP32_V1 = the v1 aircraft on the alternative board,
// an Arduino Nano ESP32 (the default board's profile, DEVKITC1_V1, follows).
//   * Wi-Fi telemetry (TELEM_UART 2)
//   * Pi Zero power switch on D2 (the RC PPM input is then off)
//   * landing-gear servo on D1, its position on A3
//   * boom compass on its own I2C bus: SDA A6, SCL A7 (Wire1)
//   * INA226 on I2C, so no analog battery divider or Hall sensor
//   * Pi link UART (VIO): TX A0 -> Pi RX (GPIO15), RX D0 <- Pi TX (GPIO14);
//     A0 was the analog battery input and D0 mission switch bit 2, both
//     unused on the v1 plane (INA226; missions set from the ground station)
// It is ON by default for the Nano ESP32, so the Arduino IDE builds the
// flying configuration. For a bare bench board (USB telemetry, RC PPM on
// D2, everything on one I2C bus) build with -DNANO_ESP32_V1=0.
// The gear servo pin being on does not make the gear retract: that is the
// gear_type parameter (1 = fixed / locked down, 2 = retractable).
#if defined(ARDUINO_NANO_ESP32) && !defined(NANO_ESP32_V1)
#define NANO_ESP32_V1 1
#endif
#if defined(NANO_ESP32_V1) && NANO_ESP32_V1
#if !defined(ARDUINO_NANO_ESP32)
#error "NANO_ESP32_V1 is the Arduino Nano ESP32 profile - select that board"
#endif
#ifndef TELEM_UART
#define TELEM_UART 2
#endif
#ifndef PIN_PI_POWER
#define PIN_PI_POWER D2
#endif
#ifndef PIN_I2C2_SDA
#define PIN_I2C2_SDA A6
#define PIN_I2C2_SCL A7
#endif
#ifndef PIN_CURRENT
#define PIN_CURRENT -1
#endif
#ifndef PI_LINK
#define PI_LINK 1
#endif
#if PI_LINK
#ifndef PIN_PI_TX
#define PIN_PI_TX A0
#define PIN_PI_RX D0
#endif
#ifndef PIN_BATTERY
#define PIN_BATTERY -1
#endif
#ifndef PIN_MISSION_2
#define PIN_MISSION_2 -1
#endif
#endif
#endif

// ---------------------------------------------------------------------------
// Build profile: DEVKITC1_V1 = the v1 aircraft on an Espressif
// ESP32-S3-DevKitC-1 N16R8 (ESP32-S3-WROOM-1, PCB antenna, 16 MB flash,
// 8 MB octal PSRAM). Board in the IDE: "ESP32S3 Dev Module", PSRAM "OPI
// PSRAM", Flash Size "16MB". Same features as NANO_ESP32_V1:
//   * Wi-Fi telemetry (TELEM_UART 2); the USB console on the "UART" port
//     (GPIO43/44)
//   * Pi Zero power switch on GPIO42, Pi link UART TX 17 / RX 18
//   * landing-gear servo on GPIO21, its position on GPIO1 (ADC1)
//   * boom compass on its own I2C bus: SDA 15, SCL 16 (Wire1)
//   * INA226 on I2C for the battery (GPIO2, ADC1, is free for a divider:
//     -DPIN_BATTERY=2)
// Not used for anything: GPIO35-37 (octal PSRAM), 19/20 (native USB),
// 43/44 (console), 38/48 (the on-board RGB LED, addressable), 0/3/45/46
// (strapping). The board wants 5 V on its 5V pin: a 5 V BEC from the pack.
// ON by default for "ESP32S3 Dev Module"; -DDEVKITC1_V1=0 for a bare bench
// board (USB telemetry, RC PPM on GPIO39, everything on one I2C bus).
#if defined(ARDUINO_ESP32S3_DEV) && !defined(DEVKITC1_V1)
#define DEVKITC1_V1 1
#endif
#if defined(DEVKITC1_V1) && DEVKITC1_V1
#if !defined(ARDUINO_ESP32S3_DEV)
#error "DEVKITC1_V1 is the ESP32-S3-DevKitC-1 profile - select ESP32S3 Dev Module"
#endif
#ifndef TELEM_UART
#define TELEM_UART 2
#endif
#ifndef PIN_PI_POWER
#define PIN_PI_POWER 42
#endif
#ifndef PIN_I2C2_SDA
#define PIN_I2C2_SDA 15
#define PIN_I2C2_SCL 16
#endif
// The INA226 is the only battery source: an unconnected pin would read as a
// battery voltage.
#ifndef PIN_BATTERY
#define PIN_BATTERY -1
#endif
#ifndef PIN_GEAR_SERVO
#define PIN_GEAR_SERVO 21
#define PIN_GEAR_FB    1    // ADC1
#endif
#ifndef PI_LINK
#define PI_LINK 1
#endif
#if PI_LINK
#ifndef PIN_PI_TX
#define PIN_PI_TX 17
#define PIN_PI_RX 18
#endif
#endif
#endif

// The v1 aircraft has a downward rangefinder: one that is not found at
// start-up is a fault to wait for before a take-off, not "not fitted".
#ifndef EXPECT_RANGEFINDER
#if (defined(NANO_ESP32_V1) && NANO_ESP32_V1) || (defined(DEVKITC1_V1) && DEVKITC1_V1)
#define EXPECT_RANGEFINDER 1
#else
#define EXPECT_RANGEFINDER 0
#endif
#endif
// Likewise the INA226, v1's only battery source: looked for again on the
// ground when it is not found at start-up.
#ifndef EXPECT_INA226
#define EXPECT_INA226 EXPECT_RANGEFINDER
#endif

// ---------------------------------------------------------------------------
// Pi Zero link for visual-inertial navigation (pi/vio, core/pilink.h): a
// UART to the Pi's GPIO14/15. PI_LINK 0 = not fitted (the default except
// on v1). ESP32 boards only.
#ifndef PI_LINK
#define PI_LINK 0
#endif
#if !PI_LINK || !defined(ARDUINO_ARCH_ESP32)
#undef PIN_PI_TX
#undef PIN_PI_RX
#define PIN_PI_TX -1
#define PIN_PI_RX -1
#endif

// ---------------------------------------------------------------------------
// IMU mounting. The flight code expects body axes x=forward, y=right,
// z=down. ICM-42688-P breakouts are usually mounted component side UP with
// the chip's X arrow pointing to the NOSE - that is IMU_ROT_TOP_UP_X_FWD.
// Verify with the console "sensors" command: roll right wing down => roll
// positive, nose up => pitch positive.
#define IMU_ROT_NONE 0          // chip axes are already FRD
#define IMU_ROT_TOP_UP_X_FWD 1  // chip Z up, X to the nose (most common)
#define IMU_ROT_TOP_UP_X_AFT 2  // chip Z up, X to the tail
#ifndef IMU_ROTATION
#define IMU_ROTATION IMU_ROT_TOP_UP_X_FWD
#endif

// Retractable landing gear (gear_type = 2): servo output, and the servo's
// own position read back from its potentiometer wiper (a 4th wire soldered
// to the pot's centre pin, through a 33k/47k divider so 5 V reads ~2.9 V).
// No separate down-lock switch. -1 = not fitted (the gear then counts as
// down gear_transit_s after the command). Needs an ADC1 pin on the ESP32-S3
// (ADC2 is shared with Wi-Fi).
#ifndef PIN_GEAR_SERVO
#if defined(ARDUINO_NANO_ESP32)
#define PIN_GEAR_SERVO D1
#define PIN_GEAR_FB    A3   // GPIO4, ADC1
#else
#define PIN_GEAR_SERVO -1
#define PIN_GEAR_FB    -1
#endif
#endif
// Pi Zero power switch: a logic-level switch in the Pi's 5 V feed (e.g. an
// AO3401 P-MOSFET high-side with a 2N7002 driver, or a TPS22918 load
// switch module). The flight computer turns the Pi off after pi_off_s of
// ground idle. -1 = not fitted. On the Nano ESP32 use D2 (free without an
// RC receiver; it then replaces the PPM input).
#ifndef PIN_PI_POWER
#define PIN_PI_POWER -1
#endif
// Second I2C bus for the boom compass (ESP32 only). -1 = the compass shares
// the main bus. Main bus pins: -1 = the board's SDA / SCL.
#ifndef PIN_I2C2_SDA
#define PIN_I2C2_SDA -1
#define PIN_I2C2_SCL -1
#endif
#ifndef PIN_I2C_SDA
#if defined(ARDUINO_ESP32S3_DEV)
#define PIN_I2C_SDA 8
#define PIN_I2C_SCL 9
#else
#define PIN_I2C_SDA -1
#define PIN_I2C_SCL -1
#endif
#endif
#ifndef PI_POWER_ON_LEVEL
#define PI_POWER_ON_LEVEL HIGH
#endif

#ifndef GEAR_UP_US
#define GEAR_UP_US   1000
#define GEAR_DOWN_US 2000
#endif

// Redundant sensors (ESP32 boards; left out on the Nano for RAM). All on
// I2C. Axis maps say which chip axis lies along the aircraft's forward,
// right and down axes (hal/orient.h) - so any of these boards may stand on
// edge or upside down. Defaults: board flat, component side up, X arrow
// to the nose.
#ifndef BACKUP_IMU_AXES          // ICM-20948 backup IMU (+ its magnetometer)
#define BACKUP_IMU_AXES {{1, -2, -3}}
#endif
#ifndef BACKUP_IMU_ADDR
#define BACKUP_IMU_ADDR 0x69     // AD0 high: keeps 0x68 free
#endif
#ifndef BOOM_MAG_AXES            // QMC5883L in the tail boom
#define BOOM_MAG_AXES {{1, -2, -3}}
#endif

// IMU bus: 1 = SPI (recommended, needs IMU_CS_PIN), 0 = I2C (address 0x68).
#ifndef IMU_USE_SPI
#define IMU_USE_SPI 1
#endif

// Battery voltage divider ratio (Vbattery / Vpin), e.g. 47k over 10k = 5.7.
// Keep the pin voltage below ~2.5 V on ESP32 (3S full = 12.6 V / 5.7 = 2.2 V).
#ifndef BATTERY_DIVIDER
#define BATTERY_DIVIDER 5.7f
#endif

// ---------------------------------------------------------------------------
#if defined(ARDUINO_ARCH_AVR) && !defined(D2)
// The AVR core has no Dn names; define them so both Nanos share one map.
#define D2 2
#define D3 3
#define D4 4
#define D5 5
#define D6 6
#define D7 7
#define D8 8
#define D9 9
#define D10 10
#endif

#if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_AVR)
// ----- Arduino Nano ESP32 (and AVR boards using the Nano pin labels) -----
#define BOARD_NAME_STR "Nano-footprint"
#define PIN_PPM          D2   // RC receiver PPM (needs an interrupt pin)
#define PIN_SERVO_AIL_L  D3
#define PIN_ESC          D4
#define PIN_SERVO_AIL_R  D5
#define PIN_SERVO_ELEV   D6
#define PIN_ARM_SWITCH   D7   // latching switch to GND = armed request
#define PIN_STATUS_LED   D8
#define PIN_SERVO_RUD    D9
#define IMU_CS_PIN       D10  // SPI: D11 MOSI, D12 MISO, D13 SCK
#ifndef PIN_BATTERY
#define PIN_BATTERY      A0
#endif
#ifndef PIN_CURRENT
#define PIN_CURRENT      A6   // current sensor output (optional), <= 3.3 V
#endif
#define PIN_MISSION_0    A1   // DIP switches to GND, bit 0..2
#define PIN_MISSION_1    A2
#ifndef PIN_MISSION_2
#if defined(ARDUINO_NANO_ESP32)
#define PIN_MISSION_2    D0   // A3 reads the landing-gear servo position
#else
#define PIN_MISSION_2    A3
#endif
#endif
// I2C: A4 = SDA, A5 = SCL (barometer, rangefinder, airspeed)
#if defined(ARDUINO_NANO_ESP32)
#define PIN_ERROR_LED    LED_RED   // on-board RGB LED (active LOW)
#define ERROR_LED_ACTIVE_LOW 1
#else
#define PIN_ERROR_LED    -1        // AVR: the status LED flickers on errors
#endif

#elif defined(ARDUINO_XIAO_ESP32S3)
// ----- Seeed XIAO ESP32-S3: only 11 pins, so the IMU uses I2C and the
// mission is chosen with the console (saved in flash), not DIP switches.
#define BOARD_NAME_STR "XIAO ESP32-S3"
#undef IMU_USE_SPI
#define IMU_USE_SPI 0
#ifndef PIN_BATTERY
#define PIN_BATTERY      D0
#endif
#define PIN_CURRENT      -1
#define PIN_ARM_SWITCH   D1
#define PIN_PPM          D2
#define PIN_SERVO_AIL_L  D3
// D4 = SDA, D5 = SCL
#define PIN_SERVO_AIL_R  D6
#define PIN_SERVO_ELEV   D7
#define PIN_SERVO_RUD    D8
#define PIN_ESC          D9
#define PIN_STATUS_LED   D10
#define PIN_ERROR_LED    LED_BUILTIN   // user LED (active LOW)
#define ERROR_LED_ACTIVE_LOW 1
#define IMU_CS_PIN       -1
#define PIN_MISSION_0    -1
#define PIN_MISSION_1    -1
#define PIN_MISSION_2    -1

#elif defined(ARDUINO_ESP32S3_DEV)
// ----- Espressif ESP32-S3-DevKitC-1 (N16R8) -----
#define BOARD_NAME_STR "ESP32-S3-DevKitC-1"
#define PIN_PPM          39
#define PIN_SERVO_AIL_L  4
#define PIN_SERVO_AIL_R  5
#define PIN_SERVO_ELEV   6
#define PIN_SERVO_RUD    7
#define PIN_ESC          14
#define PIN_ARM_SWITCH   40   // latching switch to GND = armed request
#define PIN_STATUS_LED   41
#define PIN_ERROR_LED    47   // external LED (+330 ohm); the on-board RGB is addressable
#define IMU_CS_PIN       10   // SPI (FSPI defaults): 11 MOSI, 13 MISO, 12 SCK
#ifndef PIN_BATTERY
#define PIN_BATTERY      2    // ADC1, optional divider (the INA226 is the primary source)
#endif
#ifndef PIN_CURRENT
#define PIN_CURRENT      -1   // INA226
#endif
#define PIN_MISSION_0    -1   // missions are set from the ground station
#define PIN_MISSION_1    -1
#ifndef PIN_MISSION_2
#define PIN_MISSION_2    -1
#endif
// I2C bus 1: 8 = SDA, 9 = SCL

#elif defined(ARDUINO_ARCH_ESP32)
// ----- Generic ESP32 DevKit (ESP32-WROOM) -----
#define BOARD_NAME_STR "ESP32 DevKit"
#define PIN_PPM          34   // input-only pin is fine for PPM
#define PIN_SERVO_AIL_L  25
#define PIN_SERVO_AIL_R  26
#define PIN_SERVO_ELEV   27
#define PIN_SERVO_RUD    14
#define PIN_ESC          13
#define PIN_ARM_SWITCH   32
#define PIN_STATUS_LED   2    // on-board LED
#define PIN_ERROR_LED    4
#define IMU_CS_PIN       5    // SPI: 23 MOSI, 19 MISO, 18 SCK
#ifndef PIN_BATTERY
#define PIN_BATTERY      35   // ADC1 (ADC2 does not work with Wi-Fi on)
#endif
#define PIN_CURRENT      39   // ADC1, optional current sensor
#define PIN_MISSION_0    16
#define PIN_MISSION_1    17
#define PIN_MISSION_2    33
// I2C: 21 = SDA, 22 = SCL

#else
#error "Unsupported board - add a pin map to board_config.h"
#endif

#ifndef ERROR_LED_ACTIVE_LOW
#define ERROR_LED_ACTIVE_LOW 0
#endif

// ---------------------------------------------------------------------------
// Loop rate and features per architecture.
#if defined(ARDUINO_ARCH_ESP32)
#define CONTROL_RATE_HZ 200
#define HAS_FLASH_LOG 1        // LittleFS flight log in the ESP32's flash
#define HAS_PARAM_STORAGE 1    // parameters saved in NVS (Preferences)
#define I2C_CLOCK_HZ 400000
#else
#define CONTROL_RATE_HZ 100    // 16 MHz AVR: keep headroom for float maths
#define HAS_FLASH_LOG 0
#define HAS_PARAM_STORAGE 0
#define I2C_CLOCK_HZ 400000
#endif

// ---------------------------------------------------------------------------
// Ground-station telemetry link (docs/telemetry-protocol.md, ground/).
//   TELEM_UART 0: USB serial (bench, or a laptop on a long USB cable). The
//                 link starts when the ground station sends its first
//                 heartbeat, so the plain serial monitor stays readable.
//   TELEM_UART 1: a telemetry radio (e.g. 433/915 MHz SiK, 57600 baud) on a
//                 second UART, pins TELEM_RX_PIN / TELEM_TX_PIN below.
//                 Telemetry is then always on; the USB console still works.
//   TELEM_UART 2: the ESP32's own Wi-Fi (no radio to buy). By default the
//                 plane is an access point "AircraftControl" (password
//                 flyplane1, change it with "wifi ap NEWPASSWORD"); or
//                 "wifi join SSID PASSWORD" to join a phone/laptop hotspot.
//                 UDP: telemetry to port 14560, commands on 14561.
//   GS_DONGLE 1 (with TELEM_UART 2; the default on v1): the plane joins the ground dongle
//                 (firmware/Dongle, an ESP32-S3 on the laptop's USB) instead:
//                 link tiers, slim telemetry, long-range mode, ESP-NOW at the
//                 edge of range and FTM ranges to the navigation
//                 (docs/radio-link.md). FTM needs an S2/S3/C3/C6 on the plane.
#ifndef TELEM_UART
#define TELEM_UART 0
#endif
// The v1 aircraft flies with the dongle (FTM ranges find the ground station
// and keep the position from drifting). -DGS_DONGLE=0: no dongle, the plane is
// its own access point.
#ifndef GS_DONGLE
#if TELEM_UART == 2 && ((defined(NANO_ESP32_V1) && NANO_ESP32_V1) || (defined(DEVKITC1_V1) && DEVKITC1_V1))
#define GS_DONGLE 1
#else
#define GS_DONGLE 0
#endif
#endif
#ifndef TELEM_BAUD
#define TELEM_BAUD 57600
#endif
#if defined(ARDUINO_NANO_ESP32)
#define TELEM_RX_PIN D0   // board pins RX0 / TX0
#define TELEM_TX_PIN D1
#elif defined(ARDUINO_XIAO_ESP32S3)
#define TELEM_RX_PIN -1   // no free pins: use USB (TELEM_UART 0)
#define TELEM_TX_PIN -1
#elif defined(ARDUINO_ESP32S3_DEV)
#define TELEM_RX_PIN -1   // every clean pin is in use: Wi-Fi (TELEM_UART 2) or USB
#define TELEM_TX_PIN -1
#elif defined(ARDUINO_ARCH_ESP32)
#define TELEM_RX_PIN 36   // input-only pin is fine for RX (39 is the current sensor)
#define TELEM_TX_PIN 15
#else
#define TELEM_RX_PIN -1   // AVR Mega: Serial1 is fixed on pins 19 (RX) / 18 (TX)
#define TELEM_TX_PIN -1
#endif
#if TELEM_UART == 1 && defined(ARDUINO_XIAO_ESP32S3)
#error "XIAO ESP32-S3 has no free UART pins - use TELEM_UART 0 or 2 (Wi-Fi)"
#endif
#if TELEM_UART == 1 && defined(ARDUINO_ESP32S3_DEV)
#error "ESP32-S3-DevKitC-1: no free pins for a telemetry radio - use TELEM_UART 0 or 2 (Wi-Fi)"
#endif
#if TELEM_UART == 2 && !defined(ARDUINO_ARCH_ESP32)
#error "TELEM_UART 2 (Wi-Fi) needs an ESP32 board"
#endif

#endif  // BOARD_CONFIG_H
