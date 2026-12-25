// app.cpp - Board glue: reads sensors, runs the flight core at a fixed rate,
// drives servos/LEDs, logs, and provides a USB serial console.
//
// All flight logic lives in core/ (shared with the PC simulator); this file
// only moves data between the hardware and the core.
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

#include "board_config.h"
#include "pin_check.h"
#include "core/cpu_governor.h"
#include "core/events.h"
#include "core/fc_math.h"
#include "core/flight_controller.h"
#include "core/mixer.h"
#include "core/pi_power.h"
#include "core/pilink.h"
#include "core/range_power.h"
#include "hal/airspeed_ms4525.h"
#include "hal/bus.h"
#include "hal/baro_bmp280.h"
#include "hal/imu_icm20948.h"
#include "hal/mag_qmc5883l.h"
#include "hal/baro_bmp581.h"
#include "hal/imu_icm42688.h"
#include "hal/rangefinder.h"
#include "hal/baro_static.h"
#include "hal/power_ina226.h"
#include "hal/rc_ppm.h"
#include "hal/servo_out.h"
#include "hal/storage.h"
#include "link/telemetry.h"
#include "dongle_link.h"

#if defined(ARDUINO_ARCH_AVR)
#include <avr/wdt.h>
#endif
#if defined(ARDUINO_ARCH_ESP32)
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#endif
#if TELEM_UART == 2
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#endif

namespace {

fc::FlightController gFc;
hal::ImuIcm42688 gImu;
hal::BaroStatic gBaro;       // BMP581, or a BMP280 at 0x77
hal::PowerIna226 gIna;        // optional I2C current / voltage monitor
bool gInaPresent = false;
fc::PiPower gPiPower;         // Pi Zero 5 V switch (PIN_PI_POWER) and its shutdown
bool gPiOn = true;            // what the switch is set to
bool gLogOk = false;          // flight log started
// Pi link (visual-inertial navigation, pi/vio): UART to the Pi's GPIO14/15.
#if PI_LINK && defined(ARDUINO_ARCH_ESP32)
#define HAS_PI_LINK 1
HardwareSerial gPiSerial(TELEM_UART == 1 ? 2 : 1);
pilink::Parser gPiParser;
uint32_t gPiStateMs = 0;
uint32_t gPiImuDrops = 0;     // IMU frames not sent: UART buffer full
uint32_t gPiHealthMs = 0;     // last HEALTH from the Pi (0 = none yet)
bool gPiUartOn = false;
// The UART runs only while the Pi has power. An idle TX line sits at 3.3 V:
// into an unpowered Pi it would feed the whole board through the input's
// protection diode. Off, both pins are pulled low.
void piUart(bool on) {
  if (on == gPiUartOn) return;
  gPiUartOn = on;
  if (on) {
    // Large enough buffers that a VIO burst or a busy cycle never blocks.
    gPiSerial.setRxBufferSize(1024);
    gPiSerial.setTxBufferSize(512);
    gPiSerial.begin(static_cast<uint32_t>(gFc.params().pi_baud), SERIAL_8N1, PIN_PI_RX, PIN_PI_TX);
  } else {
    gPiSerial.end();
    pinMode(PIN_PI_TX, INPUT_PULLDOWN);
    pinMode(PIN_PI_RX, INPUT_PULLDOWN);
  }
}
#else
#define HAS_PI_LINK 0
#endif
uint32_t gImuReadUs = 0;      // when the main IMU was read this cycle
uint16_t gRangeHz = 0;
hal::Rangefinder gRange;
hal::AirspeedMs4525 gAirspeed;
hal::RcPpm gRc;
hal::ServoOut gServos;
#if defined(ARDUINO_ARCH_ESP32)
hal::SingleServo gGearServo;  // retractable landing gear
#endif
hal::FlightLog gLog;

FcSensorFrame gFrame;
tlm::ImuMean gMeanImu;   // gyro and accelerometer between two telemetry frames
FcOutputs gOut;
bool gBaroPresent = false, gRangePresent = false, gAirspeedPresent = false;
#if FC_REDUNDANCY
hal::ImuIcm20948 gImu2;      // backup IMU + backup magnetometer
hal::MagQmc5883l gMag1;      // boom magnetometer
hal::BaroBmp280 gBaro2;      // pitot barometer
bool gImu2Present = false, gMag1Present = false, gBaro2Present = false;
#endif
bool gConsoleArm = false;

// ---- Watchdog and restart in the air ----
// The loop must check in every cycle; if it stops for kWdtMs the chip
// resets. LEDC keeps sending the last pulses while the CPU is stuck, so
// without the watchdog a hang would freeze the surfaces and hold the
// motor at its last throttle.
const uint32_t kWdtMs = 1000;
#if defined(ARDUINO_ARCH_ESP32)
// Kept in RTC memory, which survives a watchdog, crash or brown-out reset
// (not a power-up). Written once a second while flying, cleared on the
// ground, so a reset in the air can carry on with a glide-down.
struct AirStore {
  uint32_t magic;
  fc::FlightController::AirState s;
  uint32_t check;
};
RTC_NOINIT_ATTR AirStore gAirStore;
const uint32_t kAirMagic = 0xA17F1E57u;
uint32_t airCheck(const AirStore& a) {
  const uint8_t* b = reinterpret_cast<const uint8_t*>(&a.s);
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < sizeof(a.s); ++i) h = (h ^ b[i]) * 16777619u;
  return h ^ a.magic;
}
uint32_t gAirStoreMs = 0;
bool gAirStoreValid = false;
#endif
void feedWatchdog() {
#if defined(ARDUINO_ARCH_ESP32)
  esp_task_wdt_reset();
#elif defined(ARDUINO_ARCH_AVR)
  wdt_reset();
#endif
}
uint32_t gReinitMs = 0;   // last attempt to restart failed sensors (on the ground)
uint8_t gStoredMission = FC_MISSION_NONE;
bool gStream = false;       // print telemetry to the console at 10 Hz
bool gServoTest = false;
uint32_t gServoTestStartMs = 0;
uint32_t gCycle = 0;
uint32_t gNextCycleUs = 0;
uint32_t gMaxLoopUs = 0;
uint32_t gBusWaitUs = 0;      // of this cycle: waiting for the I2C sensors
uint32_t gConsoleDropped = 0; // event lines not printed: console buffer full
float gCpuPct = 0.0f;       // share of the control period spent working (filtered)
#if defined(ARDUINO_ARCH_ESP32)
// The loop sleeps between cycles: a hardware timer wakes the loop task once
// a period, and in between the CPU idles (FreeRTOS idle = clock gated)
// instead of spinning on micros(). Saves roughly 20-40 mA at 160-240 MHz.
esp_timer_handle_t gCycleTimer = nullptr;
TaskHandle_t gLoopTask = nullptr;
uint32_t gTimerPeriodUs = 0;
void IRAM_ATTR onCycleTimer(void*) {
  if (gLoopTask) xTaskNotifyGive(gLoopTask);
}
void startCycleTimer(uint32_t periodUs) {
  if (!gCycleTimer || periodUs == gTimerPeriodUs) return;
  esp_timer_stop(gCycleTimer);
  esp_timer_start_periodic(gCycleTimer, periodUs);
  gTimerPeriodUs = periodUs;
}
// CPU clock in flight: 160 MHz, 240 MHz only while the load needs it.
fc::CpuGovernor gCpuGov;
uint32_t cpuMhzWanted(bool idle, bool save) {
  if (idle) return 80;
  if (save) return 160;
  return gCpuGov.boost() ? 240 : 160;
}
#endif
bool gWasArmed = false;
const uint32_t kPeriodUs = 1000000UL / CONTROL_RATE_HZ;
// On the ground with nothing to do, the loop runs at kIdleHz and every
// sensor at its slowest rate that still keeps the health checks happy.
const uint32_t kIdleHz = 25;
uint32_t gLoopHz = CONTROL_RATE_HZ;
uint32_t gPeriodUs = kPeriodUs;
bool gIdle = false;

// ---- Ground-station link ----
#if TELEM_UART == 1
#define TLM_PORT Serial1
#elif TELEM_UART == 0
#define TLM_PORT Serial
#endif
tlm::Scheduler gTlmSched;
tlm::GcsLink gLink;              // heartbeat + manual-control rules (shared code)
enum TlmMode { TLM_AUTO = 0, TLM_ON, TLM_OFF };
TlmMode gTlmMode = TLM_AUTO;
tlm::Profile gBaseProfile = tlm::PROFILE_USB;  // profile when not power saving
bool gGcsManualActive = false;   // ground station is flying right now
uint32_t gTlmDropped = 0;        // frames skipped because the port was busy
const uint32_t kTlmAutoTimeoutMs = 5000;  // USB: stop streaming without a GCS
uint32_t gAszeroUntilMs = 0;     // airspeed re-zero in progress until then

#if TELEM_UART == 2
// ---- Wi-Fi: UDP to the ground station (port 14560), listen on 14561 ----
WiFiUDP gUdp;
IPAddress gGcsIp;
bool gGcsIpKnown = false;
const uint16_t kUdpGcsPort = 14560, kUdpAircraftPort = 14561;
char gWifiSsid[33] = "", gWifiPass[65] = "";

// Telemetry goes out in batches: every frame due in the last ~100 ms in one
// UDP packet (the ground station splits packets into lines), instead of one
// small packet per frame. Fewer transmissions = less radio-on time and
// airtime. Events and command replies are sent at once.
const uint32_t kUdpBatchMs = 100;
const size_t kUdpBatchMax = 1400;  // stays under one Ethernet-sized packet
char gUdpBatch[kUdpBatchMax];
size_t gUdpBatchLen = 0;
uint32_t gUdpBatchStartMs = 0;
uint32_t gUdpPackets = 0;

// Optional transmit-power control ("wifi txauto on"): while the ground
// station's signal is strong the radio sends at 11 dBm instead of 19.5 dBm.
// Off by default: it trades link margin for battery.
bool gTxAuto = false;
bool gTxLow = false;
uint32_t gTxStrongSinceMs = 0, gTxCheckMs = 0;

void wifiStart() {
#if HAS_DONGLE_LINK
  // Ground dongle (docs/radio-link.md): join its access point on the fixed
  // channel, ESP-NOW and FTM on top. "wifi join" still overrides it.
  if (!gWifiSsid[0]) {
    dongle::begin(gWifiPass);
    gUdp.begin(kUdpAircraftPort);
    gGcsIpKnown = false;
    return;
  }
#endif
  WiFi.persistent(false);
  WiFi.setSleep(false);  // power save adds 100+ ms latency
  if (gWifiSsid[0]) {
    // Join a network: phone hotspot, laptop hotspot or a field router.
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(gWifiSsid, gWifiPass);
  } else {
    // Default: the plane is the access point. Join "AircraftControl" from
    // the laptop/phone (password below) and the plane is 192.168.4.1.
    WiFi.mode(WIFI_AP);
    WiFi.softAP("AircraftControl", gWifiPass[0] ? gWifiPass : "flyplane1");
  }
  gUdp.begin(kUdpAircraftPort);
  gGcsIpKnown = false;
}

void wifiStatus() {
  if (WiFi.getMode() == WIFI_AP) {
    Serial.print(F("wifi: access point 'AircraftControl', IP "));
    Serial.print(WiFi.softAPIP());
    Serial.print(F(", clients "));
    Serial.println(WiFi.softAPgetStationNum());
  } else {
    Serial.print(F("wifi: joining '"));
    Serial.print(gWifiSsid);
    Serial.print(WiFi.status() == WL_CONNECTED ? F("' connected, IP ") : F("' not connected "));
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print(WiFi.localIP());
      Serial.print(F(", signal "));
      Serial.print(WiFi.RSSI());
      Serial.print(F(" dBm"));
    }
    Serial.println();
  }
#if HAS_DONGLE_LINK
  if (!gWifiSsid[0]) dongle::status();
#endif
  Serial.print(F("ground station: "));
  if (gGcsIpKnown) Serial.println(gGcsIp); else Serial.println(F("not heard yet (broadcasting)"));
}
#endif

// --------------------------------------------------------------------------
// Event output: console + flight log
// --------------------------------------------------------------------------
bool telemetryActive();
void sendTelemetryFrame(const char* buf, size_t len, bool important);

// Console output from the control loop. The serial port (115200 baud: 87 us a
// byte) must never hold up a cycle, so a line that does not fit the transmit
// buffer is dropped and counted. Only for events and notes: they are also in
// the flight log and the telemetry. Replies to typed commands always print.
void consoleLine(const char* line) {
#if defined(ARDUINO_ARCH_ESP32) && !(defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT)
  if (static_cast<size_t>(Serial.availableForWrite()) < strlen(line) + 2) {
    ++gConsoleDropped;
    return;
  }
#endif
  Serial.println(line);
}

void onEvent(void*, uint32_t timeMs, fc::EventId id, float value) {
#if HAS_PARAM_STORAGE
  if (id == fc::EV_GEAR_CAL && value > 0.0f) hal::saveParams(gFc.params());
#endif
  char text[64];
  fc::eventText(id, text, sizeof(text));
  if (telemetryActive()) {
    char full[96];
    if (id == fc::EV_PHASE) {
      snprintf(full, sizeof(full), "%s %s", text,
               fc::phaseName(static_cast<uint8_t>(value)));
    } else {
      // No %f on AVR: print value with 3 decimals by hand.
      const long milli = static_cast<long>(value * 1000.0f + (value < 0 ? -0.5f : 0.5f));
      const long a = milli < 0 ? -milli : milli;
      snprintf(full, sizeof(full), "%s %s%ld.%03ld", text, milli < 0 ? "-" : "",
               a / 1000, a % 1000);
    }
    char frame[tlm::kMaxLine];
    const size_t n = tlm::encodeEvt(frame, sizeof(frame), timeMs, fc::eventLevel(id), full);
    sendTelemetryFrame(frame, n, true);
  }
  {
    const uint8_t lvl = fc::eventLevel(id);
    char val[16];
    if (id == fc::EV_PHASE) {
      strncpy(val, fc::phaseName(static_cast<uint8_t>(value)), sizeof(val) - 1);
      val[sizeof(val) - 1] = '\0';
    } else {
      // (by hand: no %f on AVR; larger values than this are not sent)
      const float v = value > 2.0e6f ? 2.0e6f : value < -2.0e6f ? -2.0e6f : value;
      const long milli = static_cast<long>(v * 1000.0f + (v < 0 ? -0.5f : 0.5f));
      const long a = milli < 0 ? -milli : milli;
      snprintf(val, sizeof(val), "%s%ld.%03ld", milli < 0 ? "-" : "", a / 1000, a % 1000);
    }
    char line[112];
    snprintf(line, sizeof(line), "[%5lu.%03lu] %s%s %s", static_cast<unsigned long>(timeMs / 1000),
             static_cast<unsigned long>(timeMs % 1000), lvl == 2 ? "ERROR " : (lvl == 1 ? "WARN  " : ""), text, val);
    consoleLine(line);
  }
#if HAS_FLASH_LOG
  if (gLog.active()) {
    char line[112];
    const char* word = id == fc::EV_PHASE ? fc::phaseName(static_cast<uint8_t>(value)) : nullptr;
    if (tlm::encodeLogEvent(line, sizeof(line), timeMs, text, word, value)) gLog.line(line);
  }
#endif
}

// --------------------------------------------------------------------------
// Power by phase: the rangefinder only ranges fast near the ground, and the
// Pi Zero (the biggest load on the ground) is shut down and switched off after
// pi_off_s of ground idle, and back on when a mission is chosen, on
// "prepare", or as soon as anything starts (core/pi_power.h).
// --------------------------------------------------------------------------
void setPiPower(bool on) {
  if (PIN_PI_POWER < 0 || on == gPiOn) return;
  gPiOn = on;
#if HAS_PI_LINK
  if (!on) piUart(false);  // before the cut: nothing may feed a dead Pi
#endif
  digitalWrite(PIN_PI_POWER, on ? PI_POWER_ON_LEVEL : !PI_POWER_ON_LEVEL);
#if HAS_PI_LINK
  if (on) {
    gPiHealthMs = 0;  // a fresh start: nothing heard from it yet
    piUart(true);
  }
#endif
  Serial.println(on ? F("Pi on") : F("Pi power cut"));
}

// A mission was chosen, or "prepare": boot the Pi now, so it is ready by the
// time the plane is armed.
void wakePi() {
  if (PIN_PI_POWER >= 0 && gFc.params().vio_enable > 0.5f) gPiPower.wake(millis(), gFc.params().pi_hold_s);
}

// "pi calib": the Pi records pictures and both IMUs for the camera
// calibration (docs/vio-calibration.md), until the same command again, after
// three minutes, or when the plane is armed.
bool gPiCalib = false;
uint8_t gPiStateImu = 0;   // the IMU in the last STATE
uint32_t gPiCalibMs = 0;
void startPiCalib() {
  if (gOut.armed || gFrame.arm_request) { Serial.println(F("refused: armed")); return; }
  if (gFc.params().vio_enable < 0.5f) { Serial.println(F("refused: vio_enable is 0")); return; }
  wakePi();
  gPiCalib = true;
  gPiCalibMs = millis();
  Serial.println(F("ok: move the plane in front of the grid (docs/vio-calibration.md); pi calib again to end"));
  if (!gFc.piAlive()) Serial.println(F("the Pi is not answering yet: it starts recording once it has booted"));
}
bool piCalibOn() {
  if (gPiCalib && (gOut.armed || gFrame.arm_request || millis() - gPiCalibMs > 180000)) {
    gPiCalib = false;
    Serial.println(F("calibration recording ended"));
  }
  return gPiCalib;
}

void updatePowerSwitches(bool idle) {
  if (PIN_PI_POWER >= 0) {
    const uint32_t ms = millis();
    const bool was = gPiPower.stopping();
    uint32_t age = 0xFFFFFFFFu;
#if HAS_PI_LINK
    if (gPiHealthMs) age = ms - gPiHealthMs;
#endif
    gPiPower.update(ms, !idle, gOut.armed != 0, gFc.params().pi_off_s, age,
                    (gFc.piHealth().mode & pilink::HEALTH_MODE_POWEROFF) != 0);
    if (gPiPower.stopping() && !was) Serial.println(F("Pi shutting down (ground idle)"));
    setPiPower(gPiPower.powered());
  }
  if (gRangePresent) {
    // Fast where height above ground matters: rolling, low, landing, flying
    // by hand. High in climb, cruise, search or orbit it is stopped
    // altogether (core/range_power.h) and starts again on the way down, or as
    // soon as the approach begins, well before the flare.
    const FcStatus& st = gFc.status();
    const bool pause = fc::rangePauseWanted(gRange.paused(), st.airborne != 0, st.phase, st.altitude_m);
    if (pause && !gRange.paused()) {
      if (gRange.pause()) consoleLine("rangefinder paused (high)");
    } else if (!pause && gRange.paused()) {
      if (gRange.resume()) consoleLine("rangefinder ranging again");
    }
    if (!gRange.paused()) {
      const uint16_t hz = idle ? 5 : 40;  // 40 Hz = the VL53L1X's 20 ms budget
      if (hz != gRangeHz && gRange.setFrameRate(hz)) gRangeHz = hz;
    }
  }
}

// What the take-off waits for (core/readiness.h), as far as only the board
// knows it.
void updateReadyInputs() {
  fc::ReadyInputs in = {0, 0, 0, 0};
#if HAS_PI_LINK
  in.pi = 1;  // fitted on this profile; flying without one: vio_enable 0
#endif
  in.range = (EXPECT_RANGEFINDER || gRangePresent) ? 1 : 0;
#if HAS_DONGLE_LINK
  if (!gWifiSsid[0]) in.link = dongle::linkState();
  else in.link = gLink.heard(millis(), 1000) ? 3 : 1;
#elif TELEM_UART == 1 || TELEM_UART == 2
  in.link = gLink.heard(millis(), 1000) ? 3 : 1;
#endif
#if HAS_FLASH_LOG
  in.log = gLogOk ? 2 : 1;
#endif
  gFc.setReadyInputs(in);
}

// --------------------------------------------------------------------------
// Inputs
// --------------------------------------------------------------------------
float readBatteryVolts() {
  if (PIN_BATTERY < 0) return 0.0f;  // no divider fitted (INA226 only)
#if defined(ARDUINO_ARCH_ESP32)
  const float pinV = analogReadMilliVolts(PIN_BATTERY) * 0.001f;
#else
  const float pinV = analogRead(PIN_BATTERY) * (5.0f / 1023.0f);
#endif
  return pinV * BATTERY_DIVIDER;
}

// Current sensor (Hall or shunt amplifier): linear, A = (pin V - offset) x scale.
// A pin that reads (close to) 0 V means nothing is connected.
bool readCurrentAmps(float* amps) {
#if defined(ARDUINO_ARCH_ESP32)
  if (PIN_CURRENT < 0) return false;
  const float pinV = analogReadMilliVolts(PIN_CURRENT) * 0.001f;
  if (pinV < 0.05f) return false;
  *amps = (pinV - gFc.params().curr_offset_v) * gFc.params().curr_scale;
  return true;
#else
  (void)amps;
  return false;
#endif
}

// Sensor polling rates (Hz). Power saving keeps the IMU and the control loop
// at full rate (the plane must still be flown) and slows everything else to
// the least that keeps the estimators and the health timeouts (500 ms) happy.
// Normal rates match what each sensor produces, so reads rarely come back
// empty: BMP280 about 26 Hz (x16 oversampling), INA226 28 Hz (16 averages of
// 1.1 ms + 1.1 ms). The rangefinder is read when its next sample is due (see
// readSensors), so its entry only matters in power save and idle.
struct SensorRates { uint16_t baro, range, airspeed, battery, imu2, mag; };
const SensorRates kRatesNormal = {25, 100, 50, 28, 100, 50};
const SensorRates kRatesSave = {10, 10, 10, 5, 10, 10};
// Idle: just above the health timeouts (baro/range/airspeed 500 ms, backup
// IMU 100 ms): 5 Hz and 12.5 Hz on the 25 Hz idle loop.
const SensorRates kRatesIdle = {5, 5, 5, 5, 12, 5};
bool gPowerSave = false;

uint8_t readMissionSwitches() {
  if (PIN_MISSION_0 < 0) return gStoredMission;
  uint8_t m = 0;
  if (digitalRead(PIN_MISSION_0) == LOW) m |= 1;
  if (PIN_MISSION_1 >= 0 && digitalRead(PIN_MISSION_1) == LOW) m |= 2;
  if (PIN_MISSION_2 >= 0 && digitalRead(PIN_MISSION_2) == LOW) m |= 4;
  return m;
}

void readSensors() {
  // IMU every cycle.
  gImuReadUs = micros();
  gFrame.imu_new = gImu.read(gFrame.gyro, gFrame.accel) ? 1 : 0;
  gFrame.imu_ok = gImu.ok() ? 1 : 0;

  // Slower I2C sensors are staggered so no cycle reads them all. The CPU
  // sleeps in these transfers: their time is waiting, not work.
  const uint32_t busStartUs = micros();
  const SensorRates& r = gIdle ? kRatesIdle : (gPowerSave ? kRatesSave : kRatesNormal);
  const uint32_t div50 = gLoopHz / r.baro;        // barometer
  const uint32_t divMag = gLoopHz / r.mag ? gLoopHz / r.mag : 1;  // compasses
  const uint32_t div100 = gLoopHz / r.range;      // rangefinder
  const uint32_t divAs = gLoopHz / r.airspeed;    // airspeed
  const uint32_t divBat = gLoopHz / r.battery;    // battery V and A
  const uint32_t divImu2 = gLoopHz / r.imu2 ? gLoopHz / r.imu2 : 1;  // backup IMU
  (void)divImu2;  // (no backup IMU on the Nano)
  gFrame.baro_new = 0;
  gFrame.range_new = 0;
  gFrame.airspeed_new = 0;
  if (gBaroPresent && (gCycle % div50) == 0) {
    float p, t;
    if (gBaro.read(&p, &t)) {
      gFrame.baro_pressure_pa = p;
      gFrame.baro_temp_c = t;
      gFrame.baro_new = 1;
    }
  }
  gFrame.baro_ok = (gBaroPresent && gBaro.ok()) ? 1 : 0;

#if FC_REDUNDANCY
  // Redundant sensors stay powered and are read all the time (they are the
  // cross-check); in power-save mode they are read slowly, not switched off.
  gFrame.imu2_new = gFrame.mag1_new = gFrame.mag2_new = gFrame.baro2_new = 0;
  if (gImu2Present && (gCycle % divImu2) == 0)
    gFrame.imu2_new = gImu2.read(gFrame.gyro2, gFrame.accel2) ? 1 : 0;
  gFrame.imu2_ok = (gImu2Present && gImu2.ok()) ? 1 : 0;
  if ((gCycle % divMag) == (divMag > 3 ? 3 : 0)) {
    if (gMag1Present) gFrame.mag1_new = gMag1.read(gFrame.mag1) ? 1 : 0;
    if (gImu2Present) gFrame.mag2_new = gImu2.readMag(gFrame.mag2) ? 1 : 0;
  }
  gFrame.mag1_ok = (gMag1Present && gMag1.ok()) ? 1 : 0;
  gFrame.mag2_ok = (gImu2Present && gImu2.magOk()) ? 1 : 0;
  if (gBaro2Present && (gCycle % div50) == (div50 > 2 ? 2 : 0)) {
    float p2, t2;
    if (gBaro2.read(&p2, &t2)) {
      gFrame.baro2_pa = p2;
      gFrame.baro2_new = 1;
    }
  }
  gFrame.baro2_ok = (gBaro2Present && gBaro2.ok()) ? 1 : 0;
#endif
  // Landing-gear position from the gear servo's potentiometer wiper, 10 Hz.
#if defined(ARDUINO_ARCH_ESP32)
  if (PIN_GEAR_FB >= 0 && gFc.params().gear_type > 1.5f) {
    if (gCycle % (gLoopHz / 10 > 0 ? gLoopHz / 10 : 1) == 0)
      gFrame.gear_fb = static_cast<uint16_t>(analogRead(PIN_GEAR_FB));
  } else {
    gFrame.gear_fb = FC_GEAR_FB_NONE;
  }
#else
  gFrame.gear_fb = FC_GEAR_FB_NONE;
#endif

  // Rangefinder: normally read only once its next sample is due (one status
  // read per sample instead of 2-3 empty polls at 100 Hz); in power save
  // and idle on the slow divider.
  const bool rangeDue = gIdle || gPowerSave
      ? (gCycle % div100) == (div100 > 1 ? 1 : 0)
      : static_cast<int32_t>(millis() - gRange.nextDueMs()) >= 0;
  gFrame.range_paused = (gRangePresent && gRange.paused()) ? 1 : 0;
  if (gRangePresent && !gFrame.range_paused && rangeDue) {
    float d;
    bool in;
    if (gRange.read(&d, &in)) {
      gFrame.range_m = d;
      gFrame.range_in_limits = in ? 1 : 0;
      gFrame.range_new = 1;
    }
  }
  gFrame.range_ok = (gRangePresent && gRange.ok()) ? 1 : 0;

  if (gAirspeedPresent && (gCycle % divAs) == (divAs > 2 ? 2 : 0)) {
    float dp;
    if (gAirspeed.read(&dp)) {
      gFrame.diff_pressure_pa = dp;
      gFrame.airspeed_new = 1;
      // Zero the pitot during the first seconds after power-up (motor off),
      // or when asked to ("aszero").
      if (millis() < 4000 || millis() < gAszeroUntilMs)
        gAirspeed.accumulateZero(gAirspeed.lastRawPa());
    }
  }
  static bool zeroed = false;
  if (!zeroed && millis() >= 4000) {
    gAirspeed.finishZero();
    zeroed = true;
  }
  if (gAszeroUntilMs && millis() >= gAszeroUntilMs) {
    gAirspeed.finishZero();
    gAszeroUntilMs = 0;
    Serial.println(F("airspeed zeroed"));
  }
  gFrame.airspeed_ok = (gAirspeedPresent && gAirspeed.ok() && zeroed) ? 1 : 0;

  if ((gCycle % divBat) == 3 % (divBat ? divBat : 1)) {
    if (gInaPresent) {
      // INA226 fitted: it is the only source. A read with no new
      // conversion keeps the last values; a dead INA226 marks voltage and
      // current as missing - never fall back to the (unconnected) analog
      // pins, which would read floating voltages as battery data.
      float v, sh;
      if (gIna.read(&v, &sh)) {
        gFrame.battery_v = v * gFc.params().batt_scale;
        gFrame.battery_a = sh / (gFc.params().ina_shunt_mohm * 0.001f);
        gFrame.current_ok = 1;
      } else if (!gIna.ok()) {
        gFrame.battery_v = 0.0f;
        gFrame.current_ok = 0;
      }
    } else {
      gFrame.battery_v = readBatteryVolts() * gFc.params().batt_scale;
      float a;
      gFrame.current_ok = readCurrentAmps(&a) ? 1 : 0;
      if (gFrame.current_ok) gFrame.battery_a = a;
    }
  }
  gFrame.battery_ok = gFrame.battery_v > 2.0f ? 1 : 0;
  gBusWaitUs = micros() - busStartUs;

  gFrame.rc_ok = gRc.read(gFrame.rc_us, FC_RC_CHANNELS) ? 1 : 0;

  // Ground-station manual control enters through the RC path, so the flight
  // core's pilot-override and RC-loss logic applies unchanged (rules in
  // tlm::GcsLink::applyToFrame and docs/telemetry-protocol.md).
  gGcsManualActive = gLink.applyToFrame(gFrame, millis());
  gFrame.mission_select = readMissionSwitches();
  gFrame.arm_request =
      ((PIN_ARM_SWITCH >= 0 && digitalRead(PIN_ARM_SWITCH) == LOW) ||
       gConsoleArm)
          ? 1
          : 0;
}

// --------------------------------------------------------------------------
// Outputs
// --------------------------------------------------------------------------
void setErrorLed(bool on) {
  if (PIN_ERROR_LED < 0) return;
  digitalWrite(PIN_ERROR_LED, (on ^ (ERROR_LED_ACTIVE_LOW != 0)) ? HIGH : LOW);
}

void applyOutputs() {
  for (uint8_t i = 0; i < hal::kMaxServos; ++i) gServos.write(i, gOut.servo_us[i]);
#if defined(ARDUINO_ARCH_ESP32)
  if (gFc.params().gear_type > 1.5f) gGearServo.write(gOut.gear_down ? GEAR_DOWN_US : GEAR_UP_US);
#endif
  bool status = gOut.status_led != 0;
  if (gPowerSave && gOut.armed) status = false;  // no point lighting it in the air
  if (PIN_ERROR_LED < 0 && gOut.error_led) {
    status = ((millis() / 80) % 2) != 0;  // no error LED: fast flicker
  }
  digitalWrite(PIN_STATUS_LED, status ? HIGH : LOW);
  setErrorLed(gOut.error_led != 0);
}

// Servo direction test (disarmed only): roll right, pitch up, yaw right,
// 1.5 s each, then neutral. Motor output stays at "off".
void runServoTest() {
  const uint32_t t = millis() - gServoTestStartMs;
  fc::Efforts e = {0, 0, 0, 0};
  const char* step = nullptr;
  if (t < 1500) { e.roll = 0.6f; step = "ROLL RIGHT: left aileron DOWN, right UP"; }
  else if (t < 3000) { e.pitch = 0.6f; step = "NOSE UP: elevator trailing edge UP"; }
  else if (t < 4500) { e.yaw = 0.6f; step = "NOSE RIGHT: rudder trailing edge RIGHT"; }
  else { gServoTest = false; Serial.println(F("servo test done")); return; }
  static const char* last = nullptr;
  if (step != last) { Serial.println(step); last = step; }
  fc::mix(gFc.params(), e, false, gOut);
  for (uint8_t i = 0; i < hal::kMaxServos; ++i) gServos.write(i, gOut.servo_us[i]);
}

// --------------------------------------------------------------------------
// Telemetry
// --------------------------------------------------------------------------
void telemetryLine(char* buf, size_t len) {
  // Integer formatting (link/telemetry.cpp): printf("%f") would run software
  // double maths on the ESP32 every 40 ms.
  if (!tlm::encodeLogLine(buf, len, gFc.status(), gOut) && len) buf[0] = '\0';
}

const char* const kTelemetryHeader = tlm::kLogHeader;

#if defined(ARDUINO_ARCH_AVR)
// AVR printf has no %f: print the essentials with Serial.print instead.
void printTelemetryAvr() {
  const FcStatus& s = gFc.status();
  Serial.print(s.time_ms); Serial.print(',');
  Serial.print(fc::phaseName(s.phase)); Serial.print(',');
  Serial.print(gOut.armed); Serial.print(',');
  Serial.print(s.roll_deg, 1); Serial.print(',');
  Serial.print(s.pitch_deg, 1); Serial.print(',');
  Serial.print(s.altitude_m, 2); Serial.print(',');
  Serial.print(s.agl_m, 2); Serial.print(',');
  Serial.print(s.battery_v, 2); Serial.print(',');
  Serial.print(s.throttle, 2); Serial.print(',');
  Serial.println(s.faults, HEX);
}
#endif

// --------------------------------------------------------------------------
// Ground-station telemetry (docs/telemetry-protocol.md)
// --------------------------------------------------------------------------
bool telemetryActive() {
  if (gTlmMode == TLM_ON) return true;
  if (gTlmMode == TLM_OFF) return false;
#if TELEM_UART == 1 || TELEM_UART == 2
  return true;  // radio / Wi-Fi: always stream so the plane stays visible
#else
  return gLink.heard(millis(), kTlmAutoTimeoutMs);
#endif
}

#if TELEM_UART == 2
void flushUdpBatch(const IPAddress& dest) {
  if (gUdpBatchLen == 0) return;
  if (gUdp.beginPacket(dest, kUdpGcsPort)) {
    gUdp.write(reinterpret_cast<const uint8_t*>(gUdpBatch), gUdpBatchLen);
    if (!gUdp.endPacket()) ++gTlmDropped;
    else ++gUdpPackets;
  } else {
    ++gTlmDropped;
  }
  gUdpBatchLen = 0;
}

IPAddress gcsDest() {
  return gGcsIpKnown ? gGcsIp : (WiFi.getMode() == WIFI_AP ? WiFi.softAPBroadcastIP() : WiFi.broadcastIP());
}

// Signal of the ground station: in AP mode the strongest connected station.
int gcsRssi() {
  if (WiFi.getMode() != WIFI_AP) return WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : -127;
  wifi_sta_list_t list;
  if (esp_wifi_ap_get_sta_list(&list) != ESP_OK || list.num == 0) return -127;
  int best = -127;
  for (int i = 0; i < list.num; ++i) best = max(best, static_cast<int>(list.sta[i].rssi));
  return best;
}

// Called every cycle: sends a batch that has waited long enough, and runs
// the optional transmit-power control once a second.
void serviceUdp() {
  const uint32_t ms = millis();
  if (gUdpBatchLen && ms - gUdpBatchStartMs >= kUdpBatchMs) flushUdpBatch(gcsDest());
  if (ms - gTxCheckMs < 1000) return;
  gTxCheckMs = ms;
  if (!gTxAuto) {
    if (gTxLow) { WiFi.setTxPower(WIFI_POWER_19_5dBm); gTxLow = false; }
    return;
  }
  const int rssi = gcsRssi();
  // Lower only after 5 s of a strong signal; back to full power at once
  // when it weakens (a plane flying away loses ~6 dB per doubling of range).
  if (rssi > -50) {
    if (!gTxStrongSinceMs) gTxStrongSinceMs = ms;
    if (!gTxLow && ms - gTxStrongSinceMs > 5000) { WiFi.setTxPower(WIFI_POWER_11dBm); gTxLow = true; }
  } else {
    gTxStrongSinceMs = 0;
    if (gTxLow && rssi < -60) { WiFi.setTxPower(WIFI_POWER_19_5dBm); gTxLow = false; }
  }
}
#endif

void sendTelemetryFrame(const char* buf, size_t len, bool important) {
  if (len == 0) return;
#if HAS_DONGLE_LINK
  // Not associated with the dongle (edge of range, long-range mode
  // re-joining): the frames that are due go over ESP-NOW, one each.
  if (dongle::wantEspNow()) {
    dongle::sendEspNow(buf, len);
    return;
  }
#endif
#if TELEM_UART == 2
  // Batched (see gUdpBatch); broadcast until the ground station has been
  // heard, then straight to it.
  if (WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED) return;
  const IPAddress dest = gcsDest();
  if (gUdpBatchLen && gUdpBatchLen + len > kUdpBatchMax) flushUdpBatch(dest);
  if (len > kUdpBatchMax) return;  // cannot happen (frames are < 200 bytes)
  if (gUdpBatchLen == 0) gUdpBatchStartMs = millis();
  memcpy(gUdpBatch + gUdpBatchLen, buf, len);
  gUdpBatchLen += len;
  if (important) flushUdpBatch(dest);
#else
  // Never block the control loop on a slow port. availableForWrite() == 0
  // can also mean "not implemented" on some cores, so only trust non-zero.
  const int room = TLM_PORT.availableForWrite();
  if (room > 0 && static_cast<size_t>(room) < len && !important) {
    ++gTlmDropped;
    return;
  }
  TLM_PORT.write(reinterpret_cast<const uint8_t*>(buf), len);
#endif
}

void pollTelemetry() {
  if (!telemetryActive()) return;
#if TELEM_UART == 2
  serviceUdp();
#endif
  const uint32_t ms = millis();
  const int id = gTlmSched.due(ms);
  if (id < 0) return;
  const FcStatus& s = gFc.status();
  char buf[tlm::kMaxLine];
  size_t n = 0;
  switch (id) {
    case tlm::MSG_SYS: {
      tlm::LinkInfo li;
      li.batt_warn_v = gFc.params().batt_warn_v;
      li.batt_crit_v = gFc.params().batt_crit_v;
      li.gcs_manual = gGcsManualActive ? 1 : 0;
      li.cpu_pct = gCpuPct;
      li.power_save = gIdle ? 2 : (gPowerSave ? 1 : 0);
      n = tlm::encodeSys(buf, sizeof(buf), s, gOut, gFrame, li);
      break;
    }
    case tlm::MSG_ATT: n = tlm::encodeAtt(buf, sizeof(buf), s, gFrame); break;
    case tlm::MSG_ALT: n = tlm::encodeAlt(buf, sizeof(buf), s, gFrame); break;
    case tlm::MSG_OUT: n = tlm::encodeOut(buf, sizeof(buf), s, gOut); break;
    case tlm::MSG_IMU: { float vib; const FcSensorFrame m = gMeanImu.take(gFrame, &vib); n = tlm::encodeImu(buf, sizeof(buf), s, m, vib); break; }
    case tlm::MSG_RC: n = tlm::encodeRc(buf, sizeof(buf), s, gFrame); break;
    case tlm::MSG_SEN: n = tlm::encodeSen(buf, sizeof(buf), s, gFc.usedFrame(gFrame)); break;
    case tlm::MSG_CAL: n = tlm::encodeCal(buf, sizeof(buf), s, gFc.calStatus()); break;
    case tlm::MSG_SPD:
      n = tlm::encodeSpd(buf, sizeof(buf), s, gFc.calStatus(), gFc.params().cruise_obj,
                         gFc.params().cruise_speed_mps);
      break;
    case tlm::MSG_TKO:
      n = tlm::encodeTko(buf, sizeof(buf), s, gFc.takeoff(), gFc.takeoff().speeds.runwayLen,
                         gFc.params().fbw_mode);
      break;
#if FC_REDUNDANCY
    case tlm::MSG_RED:
      n = tlm::encodeRed(buf, sizeof(buf), s, gFc.redundancy(), gFc.params().as_src);
      break;
#endif
#if FC_NAV
    // Nothing to say about navigation or the Pi with VIO switched off.
    case tlm::MSG_NAV:
      if (gFc.params().vio_enable > 0.5f) n = tlm::encodeNav(buf, sizeof(buf), s, gFc.nav());
      break;
    case tlm::MSG_PI:
      if (gFc.params().vio_enable > 0.5f) {
        pilink::State ps;
        gFc.piState(&ps);
        n = tlm::encodePi(buf, sizeof(buf), s, gFc.piHealth(), gFc.piAlive(), ps.vio_req);
      }
      break;
#endif
#if HAS_DONGLE_LINK
    case tlm::MSG_LNK: {
      tlm::LnkInfo li;
      dongle::fillLnk(li, gFc.nav(), ms);
      tlm::fillReach(li, gFc);
      n = tlm::encodeLnk(buf, sizeof(buf), s, li);
      break;
    }
    case tlm::MSG_DLC: {
      tlm::DlcInfo d;
      radio::fillDlc(d, gFc);
      n = tlm::encodeDlc(buf, sizeof(buf), s, d);
      break;
    }
    case tlm::MSG_RNG: {
      tlm::RngInfo d;
      radio::fillRng(d, gFc);
      if (d.n) n = tlm::encodeRng(buf, sizeof(buf), s, d);
      break;
    }
    case tlm::MSG_DFT: {
      tlm::DftInfo d;
      radio::fillDft(d, gFc);
      if (d.ok || d.locked) n = tlm::encodeDft(buf, sizeof(buf), s, d);
      break;
    }
#endif
    case tlm::MSG_RDY: {
      const fc::ReadyStatus& r = gFc.ready();
      tlm::RdyInfo d;
      d.stage = r.stage;
      d.unmet = r.unmet;
      d.skipped = r.skipped;
      d.leftS = r.left_s;
      d.piPower = PIN_PI_POWER < 0 ? 3 : static_cast<uint8_t>(gPiPower.state());
      d.piHoldS = gPiPower.holdLeftS(ms);
      n = tlm::encodeRdy(buf, sizeof(buf), s, d);
      break;
    }
#if FC_NAV
    case tlm::MSG_RWY:
      if (gOut.armed) n = tlm::encodeRwy(buf, sizeof(buf), s, gFc.runwayInfo());
      break;
    case tlm::MSG_FPL: {
      const fc::FlightController::PlanInfo p = gFc.planInfo();
      if (p.state) n = tlm::encodeFpl(buf, sizeof(buf), s, p);
      break;
    }
    case tlm::MSG_NFZ: {
      const fc::FlightController::NoFlyInfo z = gFc.noFlyInfo();
      if (z.state) n = tlm::encodeNfz(buf, sizeof(buf), s, z);
      break;
    }
    case tlm::MSG_ECO:
      if (gFc.inFlight()) n = tlm::encodeEco(buf, sizeof(buf), s, gFc);
      break;
    case tlm::MSG_GLD:
      if (gFc.inFlight()) n = tlm::encodeGld(buf, sizeof(buf), s, gFc);
      break;
    case tlm::MSG_GLP:
      if (gFc.inFlight()) n = tlm::encodeGlp(buf, sizeof(buf), s, gFc);
      break;
#endif
    default: break;
  }
  sendTelemetryFrame(buf, n, false);
#if HAS_DONGLE_LINK
  if (n) dongle::noteTlm(ms, n, id == tlm::MSG_NAV);
#endif
  gTlmSched.sent(id, ms);
}

void handleCommand(char* line);

void handleGcsLine(const char* line) {
  char cmd[64];
  // Corrupted frames return GCS_NONE and are ignored silently.
  const tlm::GcsKind kind = gLink.onLine(line, millis(), cmd, sizeof(cmd));
#if HAS_DONGLE_LINK
  if (kind != tlm::GCS_NONE) dongle::onGcsFrame(millis(), kind == tlm::GCS_HEARTBEAT, gLink.lastHeartbeatSeq());
#endif
  if (kind == tlm::GCS_COMMAND || kind == tlm::GCS_COMMAND_REPEAT) {
    if (kind == tlm::GCS_COMMAND) {  // a repeat (lost ACK) is only acknowledged again
      char copy[sizeof(cmd)];
      memcpy(copy, cmd, sizeof(cmd));
      handleCommand(copy);  // replies on the USB console as usual
    }
    char buf[tlm::kMaxLine];
    sendTelemetryFrame(buf, tlm::encodeAck(buf, sizeof(buf), gLink.ackCmd(), true,
                                           kind == tlm::GCS_COMMAND ? "done" : "repeat"), true);
  }
}

// --------------------------------------------------------------------------
// Console
// --------------------------------------------------------------------------
char gLine[96];
uint8_t gLineLen = 0;

void printStatus() {
  const FcStatus& s = gFc.status();
  Serial.print(F("board ")); Serial.print(F(BOARD_NAME_STR));
  Serial.print(F("  phase ")); Serial.print(fc::phaseName(s.phase));
  Serial.print(F("  armed ")); Serial.print(gOut.armed);
  Serial.print(F("  mission ")); Serial.print(gFrame.mission_select);
  Serial.print(F("  calibrated ")); Serial.println(s.calibrated);
  Serial.print(F("roll ")); Serial.print(s.roll_deg, 1);
  Serial.print(F("  pitch ")); Serial.print(s.pitch_deg, 1);
  Serial.print(F("  yaw ")); Serial.print(s.yaw_deg, 1);
  Serial.print(F("  alt ")); Serial.print(s.altitude_m, 2);
  Serial.print(F("  agl ")); Serial.print(s.agl_m, 2);
  Serial.print(F("  batt ")); Serial.print(s.battery_v, 2);
  Serial.print(F("  faults 0x")); Serial.println(s.faults, HEX);
  Serial.print(F("sensors: imu ")); Serial.print(gImu.ok());
  Serial.print(F(" (whoami 0x")); Serial.print(gImu.whoAmI(), HEX);
  Serial.print(F(")  baro ")); Serial.print(gBaroPresent && gBaro.ok());
  Serial.print(F("  range ")); Serial.print(gRangePresent && gRange.ok());
  Serial.print(F("  airspeed ")); Serial.print(gAirspeedPresent && gAirspeed.ok());
  Serial.print(F("  rc ")); Serial.println(gFrame.rc_ok);
#if FC_REDUNDANCY
  Serial.print(F("backup: imu2 ")); Serial.print(gImu2Present && gImu2.ok());
  Serial.print(F(" (whoami 0x")); Serial.print(gImu2.whoAmI(), HEX);
  Serial.print(F(")  mag boom ")); Serial.print(gMag1Present && gMag1.ok());
  Serial.print(F("  mag imu2 ")); Serial.print(gImu2.magOk());
  Serial.print(F("  pitot baro ")); Serial.println(gBaro2Present && gBaro2.ok());
#endif
  Serial.print(F("loop max ")); Serial.print(gMaxLoopUs);
  Serial.print(F(" us of ")); Serial.print(kPeriodUs);
#if defined(ARDUINO_ARCH_ESP32)
  Serial.print(F("  cpu busy ")); Serial.print(gCpuGov.busyPct(), 1);
  Serial.print(F(" % at ")); Serial.print(getCpuFrequencyMhz()); Serial.print(F(" MHz"));
#endif
  Serial.print(F("  console lines dropped ")); Serial.println(gConsoleDropped);
}

void printSensors() {
  Serial.print(F("gyro rad/s ")); Serial.print(gFrame.gyro[0], 3); Serial.print(' ');
  Serial.print(gFrame.gyro[1], 3); Serial.print(' '); Serial.println(gFrame.gyro[2], 3);
  Serial.print(F("accel m/s2 ")); Serial.print(gFrame.accel[0], 2); Serial.print(' ');
  Serial.print(gFrame.accel[1], 2); Serial.print(' '); Serial.println(gFrame.accel[2], 2);
  Serial.print(F("  (level & still should read about 0 0 -9.8)"));
  Serial.println();
  Serial.print(F("baro Pa ")); Serial.print(gFrame.baro_pressure_pa, 1);
  Serial.print(F("  temp C ")); Serial.println(gFrame.baro_temp_c, 1);
  Serial.print(F("range m ")); Serial.print(gFrame.range_m, 2);
  Serial.print(F(" valid ")); Serial.println(gFrame.range_in_limits);
  Serial.print(F("pitot Pa ")); Serial.println(gFrame.diff_pressure_pa, 1);
#if FC_REDUNDANCY
  Serial.print(F("gyro2 rad/s ")); Serial.print(gFrame.gyro2[0], 3); Serial.print(' ');
  Serial.print(gFrame.gyro2[1], 3); Serial.print(' '); Serial.println(gFrame.gyro2[2], 3);
  Serial.print(F("accel2 m/s2 ")); Serial.print(gFrame.accel2[0], 2); Serial.print(' ');
  Serial.print(gFrame.accel2[1], 2); Serial.print(' '); Serial.println(gFrame.accel2[2], 2);
  Serial.print(F("mag boom G ")); Serial.print(gFrame.mag1[0], 3); Serial.print(' ');
  Serial.print(gFrame.mag1[1], 3); Serial.print(' '); Serial.println(gFrame.mag1[2], 3);
  Serial.print(F("mag imu2 G ")); Serial.print(gFrame.mag2[0], 3); Serial.print(' ');
  Serial.print(gFrame.mag2[1], 3); Serial.print(' '); Serial.println(gFrame.mag2[2], 3);
  Serial.print(F("  (nose north, level: x positive, y near 0, z positive in the northern hemisphere)"));
  Serial.println();
  Serial.print(F("pitot baro Pa ")); Serial.println(gFrame.baro2_pa, 1);
#endif
  Serial.print(F("battery V ")); Serial.println(gFrame.battery_v, 2);
  Serial.print(F("rc us"));
  for (uint8_t i = 0; i < FC_RC_CHANNELS; ++i) {
    Serial.print(' ');
    Serial.print(gFrame.rc_us[i]);
  }
  Serial.println(gFrame.rc_ok ? F("  (ok)") : F("  (no signal)"));
}

void printHelp() {
  Serial.println(F("commands:"));
  Serial.println(F("  status | sensors | stream (toggle 10 Hz telemetry)"));
  Serial.println(F("  calib            re-calibrate (keep still & level)"));
  Serial.println(F("  servotest        move surfaces to check directions"));
  Serial.println(F("  mission N        0 none,1 calib,2 taxi,3 circuit,4 orbit,5 tune,6 flight plan"));
  Serial.println(F("  arm yes | disarm bench arming (MOTOR WILL RUN!)"));
  Serial.println(F("  arm override     stop waiting for the Pi, rangefinder, gear, link"));
  Serial.println(F("  prepare          boot the Pi now (choosing a mission does too)"));
  Serial.println(F("  tlm on|off|auto | tlm usb|radio   ground-station link"));
  Serial.println(F("  aszero           re-zero the airspeed sensor (no wind on it)"));
  Serial.println(F("  avoid climb|left|right|off   obstacle avoidance (in flight)"));
  Serial.println(F("  eco | eco reset              best range speed: what it has learned, forget it"));
  Serial.println(F("  glide                        motor off, circle down and land"));
  Serial.println(F("  gear up|down                 retractable gear (manual flying)"));
  Serial.println(F("  gear cal                     calibrate the gear servo feedback (bench)"));
  Serial.println(F("  pi on|off                    switch the Pi Zero's 5 V (PIN_PI_POWER)"));
  Serial.println(F("  pi calib                     record for the camera calibration (again: end)"));
#if FC_NAV
  Serial.println(F("  runway here | runway DN DE HDG [ok]   where to land with land_at 2 (m from the dongle)"));
#endif
  Serial.println(F("  vio                          Pi and visual-inertial navigation status"));
  Serial.println(F("  fbw stab|direct              manual flying: stabilized or direct"));
#if FC_REDUNDANCY
  Serial.println(F("  magcal start|stop            compass calibration (turn the plane around)"));
  Serial.println(F("  magmot start|stop            compass motor test (PROPELLER SPINS)"));
#endif
  Serial.println(F("  powersave on|off             minimum sensor and telemetry rates"));
#if TELEM_UART == 2
  Serial.println(F("  wifi | wifi ap [PASSWORD] | wifi join SSID PASSWORD"));
#endif
#if FC_PARAM_TABLE
  Serial.println(F("  params | get NAME | set NAME VALUE | save | defaults"));
#endif
#if HAS_FLASH_LOG
  Serial.println(F("  logs | dump N | erase"));
#endif
}

void handleCommand(char* line) {
  char* cmd = strtok(line, " ");
  if (!cmd) return;
  char* a1 = strtok(nullptr, " ");
  char* a2 = strtok(nullptr, " ");
  const bool armed = gOut.armed != 0;

  if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
    printHelp();
  } else if (!strcmp(cmd, "status")) {
    printStatus();
  } else if (!strcmp(cmd, "sensors")) {
    printSensors();
  } else if (!strcmp(cmd, "stream")) {
    gStream = !gStream;
#if !defined(ARDUINO_ARCH_AVR)
    if (gStream) Serial.println(kTelemetryHeader);
#endif
  } else if (!strcmp(cmd, "calib")) {
    gFc.requestCalibration();
  } else if (!strcmp(cmd, "servotest")) {
    if (armed) {
      Serial.println(F("refused: disarm first"));
    } else {
      gServoTest = true;
      gServoTestStartMs = millis();
    }
  } else if (!strcmp(cmd, "mission") && a1) {
    const int m = atoi(a1);
    if (armed || m < 0 || m >= FC_MISSION_COUNT) {
      Serial.println(F("refused"));
    } else {
      gStoredMission = static_cast<uint8_t>(m);
      hal::saveMission(gStoredMission);
      if (PIN_MISSION_0 >= 0) Serial.println(F("note: DIP switches override this"));
      Serial.print(F("mission ")); Serial.println(m);
      if (m >= FC_MISSION_TAXI) wakePi();  // also when it is the same one again
    }
  } else if (!strcmp(cmd, "arm")) {
    if (a1 && !strcmp(a1, "yes")) {
      gConsoleArm = true;
      Serial.println(F("arm requested - PROPELLER WILL SPIN after the countdown"));
    } else if (a1 && !strcmp(a1, "override")) {
      Serial.println(gFc.requestArmOverride() ? F("arm override: countdown starts")
                                              : F("arm override refused: not waiting"));
    } else {
      Serial.println(F("type 'arm yes' to confirm"));
    }
  } else if (!strcmp(cmd, "tlm") && a1) {
    if (!strcmp(a1, "on")) gTlmMode = TLM_ON;
    else if (!strcmp(a1, "off") && armed) Serial.println(F("refused while armed (it would cut the link)"));
    else if (!strcmp(a1, "off")) gTlmMode = TLM_OFF;
    else if (!strcmp(a1, "auto")) gTlmMode = TLM_AUTO;
    else if (!strcmp(a1, "usb")) gTlmSched.setProfile(gBaseProfile = tlm::PROFILE_USB);
    else if (!strcmp(a1, "radio")) gTlmSched.setProfile(gBaseProfile = tlm::PROFILE_RADIO);
    Serial.print(F("telemetry ")); Serial.print(telemetryActive() ? F("on") : F("off"));
    Serial.print(F(", dropped frames ")); Serial.println(gTlmDropped);
  } else if (!strcmp(cmd, "glide")) {
    Serial.println(gFc.requestGlide() ? F("gliding down") : F("glide refused (not flying)"));
  } else if (!strcmp(cmd, "return")) {
    const char* bad = gFc.requestReturn();
    Serial.print(bad ? F("return refused: ") : F("returning to land"));
    Serial.println(bad ? bad : "");
  } else if (!strcmp(cmd, "powersave") && a1) {
    const bool on = !strcmp(a1, "on") || !strcmp(a1, "1");
    gFc.params().power_save = on ? 1.0f : 0.0f;
    Serial.println(on ? F("power saving on") : F("power saving off"));
  } else if (!strcmp(cmd, "avoid") && a1) {
    const int k = !strcmp(a1, "climb") ? 1 : !strcmp(a1, "left") ? 2 : !strcmp(a1, "right") ? 3 : 0;
    Serial.println(gFc.requestAvoid(k) ? F("avoid ok") : F("avoid refused"));
#if FC_NAV
  } else if (!strcmp(cmd, "plan")) {
    const char* bad = gFc.planCommand(a1, a2, strtok(nullptr, " "));
    Serial.print(bad ? F("plan refused: ") : F("plan ok"));
    Serial.println(bad ? bad : "");
  } else if (!strcmp(cmd, "nofly")) {
    const char* bad = gFc.noFlyCommand(a1, a2);
    Serial.print(bad ? F("nofly refused: ") : F("nofly ok"));
    Serial.println(bad ? bad : "");
  } else if (!strcmp(cmd, "eco")) {   // the self-tuned speed: show, or forget
    if (a1 && !strcmp(a1, "reset")) {
      if (gFc.forgetEco()) {
        hal::eraseEco();
        Serial.println(F("forgotten: the next flight learns it afresh"));
      } else {
        Serial.println(F("refused while armed"));
      }
    } else {
      const fc::EcoLearned& l = gFc.eco().learned();
      Serial.print(F("nose angle at no lift ")); Serial.print(l.a0 * fc::kRadToDeg, 1);
      Serial.print(F(" deg, ")); Serial.print(l.slope * fc::kRadToDeg, 1);
      Serial.println(l.aKnown ? F(" deg per lift coefficient (learned)") : F(" deg per lift coefficient (assumed)"));
      Serial.print(F("power W = ")); Serial.print(l.p[0], 1);
      Serial.print(F(" + ")); Serial.print(l.p[1], 1);
      Serial.print(F(" v^3/1000 + ")); Serial.print(l.p[2], 2);
      Serial.println(l.pKnown ? F(" 10/v (learned)") : F(" 10/v (assumed)"));
    }
  } else if (!strcmp(cmd, "runway")) {
    char* a3 = strtok(nullptr, " ");
    char* a4 = strtok(nullptr, " ");
    Serial.println(tlm::runwayCommand(gFc, a1, a2, a3, a4) ? F("runway ok") : F("use: runway here | runway DN DE HDG [ok]"));
#endif
  } else if (!strcmp(cmd, "aszero")) {
    if (armed) Serial.println(F("refused while armed"));
    else if (gFc.params().as_src > 0.5f) {
      gFc.requestAirspeedZero();
      Serial.println(F("zeroing airspeed for 3 s - keep wind off the pitot"));
    } else if (!gAirspeedPresent) Serial.println(F("no airspeed sensor"));
    else {
      gAszeroUntilMs = millis() + 3000;
      Serial.println(F("zeroing airspeed for 3 s - keep wind off the pitot"));
    }
  } else if (!strcmp(cmd, "vio")) {
#if FC_NAV
    const pilink::Health& h = gFc.piHealth();
    Serial.print(F("Pi ")); Serial.print(gFc.piAlive() ? F("alive") : F("not heard"));
    Serial.print(F("  cpu ")); Serial.print(h.cpu_pct); Serial.print(F("%  temp "));
    Serial.print(h.temp_c); Serial.print(F(" C  clock ")); Serial.print(h.freq_mhz);
    Serial.print(F(" MHz  lag ")); Serial.print(h.lag_ms); Serial.print(F(" ms  blades "));
    Serial.print(h.blade_pct); Serial.print(F("%  dropped ")); Serial.print(h.dropped);
    Serial.print(F("  throttled 0x")); Serial.print(h.throttled, HEX);
    Serial.println(h.recording ? F("  recording") : F(""));
    pilink::State ps;
    gFc.piState(&ps);
    Serial.print(F("vio_req ")); Serial.print(ps.vio_req);
    Serial.print(F(" (0 off, 1 standby, 2 run)  quality ")); Serial.println(ps.quality);
    const fc::NavOutput& o = gFc.nav();
    Serial.print(F("nav mode ")); Serial.print(o.mode);
    Serial.print(F("  pos ")); Serial.print(o.pN, 1); Serial.print(' '); Serial.print(o.pE, 1);
    Serial.print(F(" m sd ")); Serial.print(o.posSd, 1);
    Serial.print(F("  wind ")); Serial.print(o.wN, 1); Serial.print(' '); Serial.print(o.wE, 1);
    Serial.print(F("  features ")); Serial.print(o.features);
    Serial.print(F("  status ")); Serial.println(o.vioStatus);
#if HAS_PI_LINK
    Serial.print(F("link: frames ")); Serial.print(gPiParser.frames());
    Serial.print(F("  crc errors ")); Serial.print(gPiParser.crcErrors());
    Serial.print(F("  IMU drops ")); Serial.println(gPiImuDrops);
#endif
#else
    Serial.println(F("no VIO on this board"));
#endif
  } else if (!strcmp(cmd, "pi") && a1) {
    if (PIN_PI_POWER < 0 && strcmp(a1, "calib") != 0) Serial.println(F("no Pi power switch (PIN_PI_POWER)"));
    else if (!strcmp(a1, "on")) wakePi();
    else if (!strcmp(a1, "calib") && gPiCalib) { gPiCalib = false; Serial.println(F("recording ended")); }
    else if (!strcmp(a1, "calib")) startPiCalib();
    else if (!gIdle) Serial.println(F("refused: something is running"));
    else gPiPower.requestOff();
  } else if (!strcmp(cmd, "prepare")) {
    if (PIN_PI_POWER < 0) Serial.println(F("no Pi power switch (PIN_PI_POWER)"));
    else if (gFc.params().vio_enable < 0.5f) Serial.println(F("refused: vio_enable is 0 (flying without the Pi)"));
    else { wakePi(); Serial.println(F("ok, preparing the Pi")); }
  } else if (!strcmp(cmd, "gear") && a1 && !strcmp(a1, "cal")) {
    Serial.println(gFc.requestGearCal()
                       ? F("gear calibration: HOLD THE PLANE OFF THE GROUND - gear goes up, then down")
                       : F("refused: needs retractable gear, disarmed, on the bench"));
  } else if (!strcmp(cmd, "gear") && a1) {
    const bool down = !strcmp(a1, "down");
    Serial.println(gFc.requestGear(down) ? (down ? F("gear going down") : F("gear going up"))
                                         : F("refused: fixed gear, or not flying manually"));
  } else if (!strcmp(cmd, "fbw") && a1) {
    const bool stab = !strcmp(a1, "stab") || !strcmp(a1, "on") || !strcmp(a1, "1");
    gFc.params().fbw_mode = stab ? 1.0f : 0.0f;
    Serial.println(stab ? F("manual flying: stabilized") : F("manual flying: direct"));
#if FC_REDUNDANCY
  } else if (!strcmp(cmd, "magcal") && a1) {
    const bool start = !strcmp(a1, "start");
    const bool ok = gFc.requestMagCal(start);
    Serial.println(start ? (ok ? F("compass calibration: turn the plane through every orientation")
                               : F("refused while armed"))
                         : (ok ? F("compass calibrated") : F("compass calibration failed")));
  } else if (!strcmp(cmd, "magmot") && a1) {
    const bool start = !strcmp(a1, "start");
    const bool ok = gFc.requestMagMot(start);
    Serial.println(start ? (ok ? F("compass motor test: PROPELLER WILL SPIN - hold the plane")
                               : F("refused: armed, or no current sensor"))
                         : F("compass motor test stopped"));
#endif
#if TELEM_UART == 2
  } else if (!strcmp(cmd, "wifi") && a1 && armed && strcmp(a1, "txauto") != 0) {
    Serial.println(F("refused while armed (it would restart Wi-Fi and cut the link)"));
  } else if (!strcmp(cmd, "wifi")) {
    if (a1 && !strcmp(a1, "ap")) {
      gWifiSsid[0] = '\0';
      strncpy(gWifiPass, a2 ? a2 : "", sizeof(gWifiPass) - 1);
      if (gWifiPass[0] && strlen(gWifiPass) < 8) { Serial.println(F("password needs 8+ characters")); return; }
      hal::saveWifi(gWifiSsid, gWifiPass);
      wifiStart();
    } else if (a1 && !strcmp(a1, "txauto")) {
      gTxAuto = a2 && !strcmp(a2, "on");
      Serial.println(gTxAuto ? F("transmit power: 11 dBm while the ground station is close (RSSI > -50 dBm)")
                             : F("transmit power: always 19.5 dBm"));
      return;
    } else if (a1 && !strcmp(a1, "join") && a2) {
      char* pass = strtok(nullptr, " ");
      strncpy(gWifiSsid, a2, sizeof(gWifiSsid) - 1);
      strncpy(gWifiPass, pass ? pass : "", sizeof(gWifiPass) - 1);
      hal::saveWifi(gWifiSsid, gWifiPass);
      wifiStart();
    }
    wifiStatus();
#endif
  } else if (!strcmp(cmd, "disarm")) {
    gConsoleArm = false;
    gFc.requestDisarm(false);
#if FC_PARAM_TABLE
  } else if (!strcmp(cmd, "params") && (armed || gFc.ready().stage != fc::READY_IDLE)) {
    Serial.println(F("refused while armed (the list takes over a second and stops the loop)"));
  } else if (!strcmp(cmd, "params")) {
    for (int i = 0; i < fc::paramCount(); ++i) {
      feedWatchdog();  // 14 KB at 115200 baud is longer than the watchdog
      float v = 0;
      fc::paramGet(gFc.params(), fc::paramName(i), &v);
      Serial.print(fc::paramName(i)); Serial.print(F(" = ")); Serial.print(v, 4);
      Serial.print(F("   # ")); Serial.println(fc::paramDescription(i));
    }
  } else if (!strcmp(cmd, "get") && a1) {
    float v;
    if (fc::paramGet(gFc.params(), a1, &v)) {
      Serial.print(a1); Serial.print(F(" = ")); Serial.println(v, 4);  // parsed by the GCS
    } else {
      Serial.println(F("unknown parameter"));
    }
  } else if (!strcmp(cmd, "set") && a1 && a2) {
    if (armed) {
      Serial.println(F("refused while armed"));
    } else {
      fc::Params backup = gFc.params();
      if (!fc::paramSet(gFc.params(), a1, static_cast<float>(atof(a2)))) {
        Serial.println(F("unknown parameter or out of range"));
      } else if (!gFc.applyParams()) {
        gFc.params() = backup;
        gFc.applyParams();
        Serial.println(F("rejected: inconsistent with other parameters"));
      } else {
        Serial.println(F("ok (not saved - use 'save')"));
      }
    }
  } else if (!strcmp(cmd, "save")) {
    if (armed) Serial.println(F("refused while armed (a flash write stalls the loop)"));
    else Serial.println(hal::saveParams(gFc.params()) ? F("saved") : F("save failed"));
  } else if (!strcmp(cmd, "defaults")) {
    if (!armed) {
      fc::loadDefaultParams(gFc.params());
      gFc.applyParams();
      hal::eraseParams();
      Serial.println(F("defaults restored"));
    }
#endif
#if HAS_FLASH_LOG
  } else if (!strcmp(cmd, "logs")) {
    if (armed) Serial.println(F("refused while armed"));
    else gLog.list(Serial);
  } else if (!strcmp(cmd, "dump") && a1) {
    if (armed) Serial.println(F("refused while armed"));
    else gLog.dump(Serial, atoi(a1));
  } else if (!strcmp(cmd, "erase")) {
    if (armed) Serial.println(F("refused while armed (erasing flash takes seconds)"));
    else gLog.eraseAll(Serial);
#endif
  } else {
    Serial.println(F("unknown command - type help"));
  }
}

void dispatchLine(char* line) {
#if HAS_DONGLE_LINK
  // The dongle's own answers ($BWACK: channel width) stop here.
  if (dongle::handleLine(line, millis())) return;
#endif
  if (line[0] == '$') handleGcsLine(line);  // ground-station frame
  else handleCommand(line);                 // typed console command
}

void pollConsole() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      gLine[gLineLen] = '\0';
      if (gLineLen) dispatchLine(gLine);
      gLineLen = 0;
    } else if (gLineLen < sizeof(gLine) - 1) {
      gLine[gLineLen++] = c;
    }
  }
#if TELEM_UART == 2
  // Ground-station frames over UDP (several lines per packet are fine).
  int n = gUdp.parsePacket();
  while (n > 0) {
    gGcsIp = gUdp.remoteIP();
    gGcsIpKnown = true;
    static tlm::LineAssembler udp;
    char chunk[64];
    while (n > 0) {
      const int got = gUdp.read(reinterpret_cast<uint8_t*>(chunk), sizeof(chunk));
      if (got <= 0) break;
      n -= got;
      for (int i = 0; i < got; ++i) {
        if (udp.feed(chunk[i])) {
          char line[tlm::kMaxLine];
          strncpy(line, udp.line(), sizeof(line) - 1);
          line[sizeof(line) - 1] = '\0';
          dispatchLine(line);
        }
      }
    }
    udp.feed('\n');  // a packet always ends a line
    n = gUdp.parsePacket();
  }
#endif
#if HAS_DONGLE_LINK
  // Ground frames that came over ESP-NOW (one line per packet).
  for (const char* l = dongle::nextLine(); l; l = dongle::nextLine()) {
    char line[tlm::kMaxLine];
    strncpy(line, l, sizeof(line) - 1);
    line[sizeof(line) - 1] = '\0';
    dispatchLine(line);
  }
#endif
#if TELEM_UART == 1
  static tlm::LineAssembler radio;
  while (Serial1.available()) {
    if (radio.feed(static_cast<char>(Serial1.read()))) {
      char line[tlm::kMaxLine];
      strncpy(line, radio.line(), sizeof(line) - 1);
      line[sizeof(line) - 1] = '\0';
      dispatchLine(line);
    }
  }
#endif
}

}  // namespace

// ==========================================================================
void setup() {
#if defined(ARDUINO_ARCH_ESP32)
  // The loop now sleeps between cycles (25 Hz on the ground): room for a
  // pasted console line between two reads.
  Serial.setRxBufferSize(1024);
#if !(defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT)
  // Without it print() waits for the port once the 128-byte FIFO is full:
  // two event lines in one cycle would already overrun it.
  Serial.setTxBufferSize(2048);
#endif
#endif
  Serial.begin(115200);
#if TELEM_UART == 1
#if defined(ARDUINO_ARCH_ESP32)
  Serial1.setTxBufferSize(1024);  // a full telemetry burst never blocks
  Serial1.begin(TELEM_BAUD, SERIAL_8N1, TELEM_RX_PIN, TELEM_TX_PIN);
#else
  Serial1.begin(TELEM_BAUD);
#endif
  gTlmSched.setProfile(tlm::PROFILE_RADIO);
  gBaseProfile = tlm::PROFILE_RADIO;
#elif TELEM_UART == 2
  hal::loadWifi(gWifiSsid, sizeof(gWifiSsid), gWifiPass, sizeof(gWifiPass));
  wifiStart();                     // the Wi-Fi stack runs on the other core
  gTlmSched.setProfile(tlm::PROFILE_USB);
#else
  gTlmSched.setProfile(tlm::PROFILE_USB);
#endif
#if defined(ARDUINO_ARCH_AVR)
  wdt_disable();
#endif
  // Surfaces first, at neutral. The ESC pin stays SILENT (no pulses) until
  // the parameters are loaded: "motor off" is 1000 us for a normal ESC but
  // the centre pulse for a bidirectional one, where 1000 us is full
  // reverse. With no signal at all every ESC stays stopped.
  const int8_t servoPins[hal::kMaxServos] = {
      PIN_SERVO_AIL_L, PIN_SERVO_AIL_R, PIN_SERVO_ELEV, PIN_SERVO_RUD, -1};
  const uint16_t initialUs[hal::kMaxServos] = {1500, 1500, 1500, 1500, 1000};
  gServos.begin(servoPins, initialUs);
  if (PIN_ESC >= 0) {
    pinMode(PIN_ESC, OUTPUT);
    digitalWrite(PIN_ESC, LOW);
  }
#if defined(ARDUINO_ARCH_ESP32)
  // Did the board restart in the air?
  const esp_reset_reason_t why = esp_reset_reason();
  const bool warmReset = why == ESP_RST_PANIC || why == ESP_RST_INT_WDT ||
                         why == ESP_RST_TASK_WDT || why == ESP_RST_WDT ||
                         why == ESP_RST_BROWNOUT || why == ESP_RST_SW;
  const bool airRestart = warmReset && gAirStore.magic == kAirMagic &&
                          gAirStore.check == airCheck(gAirStore);
  const fc::FlightController::AirState airSaved = gAirStore.s;
  gAirStore.magic = 0;
#endif
#if defined(ARDUINO_ARCH_ESP32)
  gGearServo.begin(PIN_GEAR_SERVO, GEAR_DOWN_US);  // power up with the gear down
#endif
  gFrame.gear_fb = FC_GEAR_FB_NONE;

  pinMode(PIN_STATUS_LED, OUTPUT);
  if (PIN_ERROR_LED >= 0) pinMode(PIN_ERROR_LED, OUTPUT);
  setErrorLed(false);
  if (PIN_ARM_SWITCH >= 0) pinMode(PIN_ARM_SWITCH, INPUT_PULLUP);
  if (PIN_MISSION_0 >= 0) pinMode(PIN_MISSION_0, INPUT_PULLUP);
  if (PIN_MISSION_1 >= 0) pinMode(PIN_MISSION_1, INPUT_PULLUP);
  if (PIN_MISSION_2 >= 0) pinMode(PIN_MISSION_2, INPUT_PULLUP);
#if defined(ARDUINO_ARCH_ESP32)
  analogReadResolution(12);
#endif

#if defined(ARDUINO_ARCH_ESP32)
  if (!airRestart) delay(300);  // let sensors power up (in the air: no time)
#else
  delay(300);
#endif
  Serial.println();
  Serial.println(F("AircraftControl flight software - type 'help'"));

  // I2C: free the bus first in case a sensor was left mid-byte by a reset.
  hal::i2cRecover(Wire, PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
#if defined(ARDUINO_ARCH_ESP32)
  if (PIN_I2C2_SDA >= 0) hal::i2cRecover(Wire1, PIN_I2C2_SDA, PIN_I2C2_SCL, I2C_CLOCK_HZ);
#endif

#if IMU_USE_SPI
  const bool imuOk = gImu.begin(IMU_CS_PIN);
#else
  const bool imuOk = gImu.begin(-1, 0x68);
#endif
  gBaroPresent = gBaro.begin();
  gRangePresent = gRange.begin();
  gInaPresent = gIna.begin();
  gAirspeedPresent = gAirspeed.begin();
#if FC_REDUNDANCY
  {
    const hal::AxisMap imu2Axes = BACKUP_IMU_AXES;
    const hal::AxisMap mag1Axes = BOOM_MAG_AXES;
    gImu2Present = gImu2.begin(imu2Axes, BACKUP_IMU_ADDR);
#if defined(ARDUINO_ARCH_ESP32)
    gMag1Present = gMag1.begin(mag1Axes, PIN_I2C2_SDA >= 0 ? Wire1 : Wire);
#else
    gMag1Present = gMag1.begin(mag1Axes);
#endif
    gBaro2Present = gBaro2.begin(0x76, true);
    Serial.print(F("backup IMU ")); Serial.print(gImu2Present ? F("ok") : F("-"));
    Serial.print(F("  boom compass ")); Serial.print(gMag1Present ? F("ok") : F("-"));
    if (gMag1Present) { Serial.print(' '); Serial.print(gMag1.name()); }
    Serial.print(F("  IMU compass ")); Serial.print(gImu2.magOk() ? F("ok") : F("-"));
    Serial.print(F("  pitot baro ")); Serial.println(gBaro2Present ? F("ok") : F("-"));
  }
#endif
  if (PIN_PI_POWER < 0 || PIN_PI_POWER != PIN_PPM) gRc.begin(PIN_PPM);
  if (PIN_PI_POWER >= 0) {
    pinMode(PIN_PI_POWER, OUTPUT);
    digitalWrite(PIN_PI_POWER, PI_POWER_ON_LEVEL);
    gPiPower.begin(millis());
  }

  Serial.print(F("IMU ")); Serial.print(imuOk ? F("ok") : F("NOT FOUND"));
  Serial.print(F("  baro ")); Serial.print(gBaroPresent ? gBaro.name() : "-");
  Serial.print(F("  INA226 ")); Serial.print(gInaPresent ? F("ok") : F("-"));
  Serial.print(F("  rangefinder ")); Serial.print(gRangePresent ? gRange.name() : "-");
  Serial.print(F("  airspeed ")); Serial.println(gAirspeedPresent ? F("ok") : F("-"));

  gFc.setEventSink(onEvent, nullptr);
  gFc.begin();
  if (hal::loadParams(gFc.params())) {
    gFc.applyParams();
    Serial.println(F("parameters loaded from flash"));
  }
#if FC_NAV
  {
    fc::EcoLearned learned;
    if (hal::loadEco(learned)) gFc.loadEco(learned);
  }
#endif
#if HAS_PI_LINK
  piUart(true);
#endif
  // Now the ESC knows what "off" is: start its pulses there.
  gServos.attach(fc::SERVO_ESC, PIN_ESC, fc::escPulse(gFc.params(), 0.0f));
  if (gFc.params().esc_3d > 0.5f) Serial.println(F("ESC: bidirectional (centre pulse = stop)"));
#if defined(ARDUINO_ARCH_ESP32)
  if (airRestart) {
    gFc.airRestart(airSaved);
    Serial.println(F("RESTARTED IN THE AIR - gliding down"));
  }
#endif
#if FC_REDUNDANCY
  // No differential airspeed sensor but a pitot barometer: airspeed from the
  // two barometers (the v1 build).
  if (!gAirspeedPresent && gBaro2Present && gFc.params().as_src < 0.5f) {
    gFc.params().as_src = 1.0f;
    Serial.println(F("airspeed from the pitot barometer (as_src = 1)"));
  }
#endif
  gStoredMission = hal::loadMission(FC_MISSION_NONE);
#if HAS_FLASH_LOG
  gLogOk = gLog.begin();
  if (gLogOk) {
    Serial.print(F("flight log: "));
    Serial.print(static_cast<unsigned long>(gLog.capacity() / 1024));
    Serial.println(gLog.inPsram() ? F(" KB buffer in PSRAM, written to flash after disarm")
                                  : F(" KB buffer (no PSRAM: about 13 s per flight), written after disarm"));
  } else {
    Serial.println(F("flight log: no filesystem"));
  }
#else
  gLog.begin();
#endif

  memset(&gFrame, 0, sizeof(gFrame));
  for (uint8_t i = 0; i < FC_RC_CHANNELS; ++i) gFrame.rc_us[i] = 1500;
  gNextCycleUs = micros();
#if defined(ARDUINO_ARCH_ESP32)
  gLoopTask = xTaskGetCurrentTaskHandle();
  esp_timer_create_args_t ta = {};
  ta.callback = &onCycleTimer;
  ta.name = "cycle";
  if (esp_timer_create(&ta, &gCycleTimer) == ESP_OK) startCycleTimer(gPeriodUs);
#endif
#if defined(ARDUINO_ARCH_AVR)
  wdt_enable(WDTO_1S);
#elif defined(ARDUINO_ARCH_ESP32)
  // Task watchdog on the loop task: reset if a cycle hangs for kWdtMs.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg;
  cfg.timeout_ms = kWdtMs;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init((kWdtMs + 999) / 1000, true);
#endif
  esp_task_wdt_add(nullptr);
#endif
}

// --------------------------------------------------------------------------
// Pi link: VIO results in; flight state (5 Hz) and, only while VIO runs, the
// IMU samples (every cycle) out. Nothing is sent while the Pi is switched
// off, and the Pi keeps its camera off unless asked to run VIO.
// --------------------------------------------------------------------------
void piService() {
#if HAS_PI_LINK
  if (!gPiUartOn) return;
  int budget = 512;  // bytes per cycle at most (20 Hz VIO is ~60 bytes a cycle)
  while (budget-- > 0 && gPiSerial.available() > 0) {
    if (!gPiParser.feed(static_cast<uint8_t>(gPiSerial.read()))) continue;
    const uint8_t* p = gPiParser.payload();
    const size_t n = gPiParser.length();
    switch (gPiParser.type()) {
      case pilink::MSG_VIO: {
        pilink::Vio m;
        if (pilink::decodeVio(p, n, &m)) gFc.pushVio(m);
        break;
      }
      case pilink::MSG_FIX: {
        pilink::Fix m;
        if (pilink::decodeFix(p, n, &m)) gFc.pushFix(m);
        break;
      }
      case pilink::MSG_RUNWAY: {
        pilink::Runway m;
        if (pilink::decodeRunway(p, n, &m)) gFc.pushRunway(m);
        break;
      }
      case pilink::MSG_HEALTH: {
        pilink::Health m;
        if (pilink::decodeHealth(p, n, &m)) {
          gFc.pushPiHealth(m);
          gPiHealthMs = millis() ? millis() : 1;
        }
        break;
      }
      default: break;
    }
  }
  const bool stopping = gPiPower.stopping();
  if (gFc.params().vio_enable < 0.5f && !stopping) return;
  pilink::State st;
  gFc.piState(&st);
  if (stopping) st.vio_req = pilink::VIO_SHUTDOWN;
  const bool calib = !stopping && piCalibOn();
  if (calib) st.vio_req = pilink::VIO_CALIB;
  uint8_t buf[pilink::kMaxFrame];
  const uint32_t ms = millis();
  // At once when it goes over to the other IMU: the Pi needs that one's zero.
  if (ms - gPiStateMs >= 200 || st.imu != gPiStateImu) {
    gPiStateImu = st.imu;
    gPiStateMs = ms;
    const size_t n = pilink::encodeState(st, buf, sizeof(buf));
    if (n && gPiSerial.availableForWrite() >= static_cast<int>(n)) gPiSerial.write(buf, n);
  }
  if (st.vio_req != pilink::VIO_RUN && !calib) return;
  // The IMU VIO uses: the one the flight computer flies on (a main IMU that
  // still answers but has frozen is not it).
  // For the calibration both, one after the other.
#if FC_REDUNDANCY
  const bool backup = gFc.redundancy().imu_active == 2;
#else
  const bool backup = false;
#endif
  auto stream = [&](uint8_t id, const float* g, const float* a) {
    pilink::ImuSample im;
    im.t_us = gImuReadUs;
    im.flags = 0;
    im.imu_id = id;
    for (int i = 0; i < 3; ++i) { im.gyro[i] = g[i]; im.accel[i] = a[i]; }
    const size_t n = pilink::encodeImu(im, buf, sizeof(buf));
    if (n && gPiSerial.availableForWrite() >= static_cast<int>(n)) gPiSerial.write(buf, n);
    else ++gPiImuDrops;
  };
  if ((!backup || calib) && gFrame.imu_ok && gFrame.imu_new) stream(0, gFrame.gyro, gFrame.accel);
#if FC_REDUNDANCY
  if ((backup || calib) && gFrame.imu2_ok && gFrame.imu2_new) stream(1, gFrame.gyro2, gFrame.accel2);
#endif
#endif
}

void loop() {
#if defined(ARDUINO_ARCH_ESP32)
  // Sleep until the cycle timer fires (the timeout only guards a dead timer).
  if (gCycleTimer) {
    const int32_t wait = static_cast<int32_t>(gNextCycleUs - micros());
    if (wait > 0) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait / 1000 + 2));
  }
#endif
  pollConsole();
  const uint32_t now = micros();
  // The timer and the micros() schedule can differ by a few microseconds:
  // run the cycle if it is due within 200 us rather than spin for it.
  if (static_cast<int32_t>(now - gNextCycleUs) < -200) return;  // not time yet
  gNextCycleUs += gPeriodUs;
  if (static_cast<int32_t>(now - gNextCycleUs) > static_cast<int32_t>(4 * gPeriodUs)) {
    gNextCycleUs = now + gPeriodUs;  // fell far behind: re-sync
  }
  feedWatchdog();
  // I2C buses: free a bus whose transfers keep failing (a device holding
  // SDA low), at most every 250 ms.
  {
    const uint32_t ms = millis();
    if (hal::i2cService(Wire, PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ, ms))
      consoleLine("I2C bus recovered");
#if defined(ARDUINO_ARCH_ESP32)
    if (PIN_I2C2_SDA >= 0 && hal::i2cService(Wire1, PIN_I2C2_SDA, PIN_I2C2_SCL, I2C_CLOCK_HZ, ms))
      consoleLine("compass I2C bus recovered");
#endif
    // On the ground, disarmed: restart sensors that stopped answering (a
    // brown-out can leave them in their power-up state). Not in flight:
    // some take a few hundred milliseconds to start.
    if (!gOut.armed && ms - gReinitMs > 5000) {
      gReinitMs = ms;
      if ((gRangePresent || EXPECT_RANGEFINDER) && !gRange.ok() && gRange.begin()) { gRangePresent = true; gRangeHz = 0; Serial.println(F("rangefinder restarted")); }
      if (gBaroPresent && !gBaro.ok() && gBaro.begin()) Serial.println(F("static barometer restarted"));
      if ((gInaPresent || EXPECT_INA226) && !gIna.ok() && gIna.begin()) { gInaPresent = true; Serial.println(F("INA226 restarted")); }
#if FC_REDUNDANCY
      if (gBaro2Present && !gBaro2.ok() && gBaro2.begin(0x76, true)) Serial.println(F("pitot barometer restarted"));
#if defined(ARDUINO_ARCH_ESP32)
      const hal::AxisMap magAxes = BOOM_MAG_AXES;
      if (gMag1Present && !gMag1.ok() && gMag1.begin(magAxes, PIN_I2C2_SDA >= 0 ? Wire1 : Wire))
        Serial.println(F("boom compass restarted"));
#endif
#endif
    }
#if defined(ARDUINO_ARCH_ESP32)
    // Save what a restart in the air needs, once a second while flying.
    if (gFc.inFlight()) {
      if (!gAirStoreValid || ms - gAirStoreMs > 1000) {
        gAirStore.s = gFc.airState();
        gAirStore.magic = kAirMagic;
        gAirStore.check = airCheck(gAirStore);
        gAirStoreMs = ms;
        gAirStoreValid = true;
      }
    } else if (gAirStoreValid) {
      gAirStore.magic = 0;
      gAirStoreValid = false;
    }
#endif
  }

  // Power saving follows the parameter (console, ground station or flash).
  const bool save = gFc.params().power_save > 0.5f;
  if (save != gPowerSave) {
    gPowerSave = save;
    gTlmSched.setProfile(save || gIdle ? tlm::PROFILE_SAVE : gBaseProfile);
#if defined(ARDUINO_ARCH_ESP32)
    setCpuFrequencyMhz(cpuMhzWanted(gIdle, save));
#endif
  }
  // Ground idle: nothing armed, nothing running -> slowest rates until a
  // mission starts (the arm request ends it at once).
  const bool idle = gFc.idle() && !gFrame.arm_request && !gServoTest && !gPiCalib;
  if (idle != gIdle) {
    gIdle = idle;
    gLoopHz = idle ? kIdleHz : CONTROL_RATE_HZ;
    gPeriodUs = 1000000UL / gLoopHz;
    gCycle = 0;
    gTlmSched.setProfile(idle || gPowerSave ? tlm::PROFILE_SAVE : gBaseProfile);
#if defined(ARDUINO_ARCH_ESP32)
    if (idle) gCpuGov.reset();  // each flight starts at 160 MHz
    gCpuPct = 0.0f;
    setCpuFrequencyMhz(cpuMhzWanted(idle, gPowerSave));
    startCycleTimer(gPeriodUs);
#if TELEM_UART == 2
    if (WiFi.getMode() == WIFI_STA) WiFi.setSleep(idle);  // modem sleep on the ground
#endif
#endif
  }
  updatePowerSwitches(idle);
  readSensors();
  updateReadyInputs();
  gFc.update(gFrame, now, gOut);
  gMeanImu.add(gFrame);
  piService();
  if (gServoTest && !gOut.armed) runServoTest();
  else applyOutputs();
  if (gOut.armed) gServoTest = false;

  // Console arm request is cleared once the flight has ended.
  // Also after a refused or cancelled attempt: the next "arm yes" is then a
  // new request instead of a switch that is still on.
  if ((gWasArmed && !gOut.armed) || gFc.armRequestSpent()) gConsoleArm = false;

  // Flight log: one file per armed flight, 25 Hz.
  if (gOut.armed && !gWasArmed) {
    gLog.startFlight();
    gLog.line(kTelemetryHeader);
  }
  if (!gOut.armed && gWasArmed) {
    gLog.endFlight();
#if FC_NAV
    // What the flight taught the plane about its best speed belongs to it.
    if (gFc.eco().changed() && hal::saveEco(gFc.eco().learned())) gFc.ecoSaved();
#endif
  }
  gWasArmed = gOut.armed != 0;

  const uint32_t div25 = CONTROL_RATE_HZ / 25;
#if HAS_FLASH_LOG
  if (gLog.active() && (gCycle % div25) == 0) {
    char line[200];
    telemetryLine(line, sizeof(line));
    gLog.line(line);
  }
#endif
  if (gStream && (gCycle % (CONTROL_RATE_HZ / 10)) == 0) {
#if defined(ARDUINO_ARCH_AVR)
    printTelemetryAvr();
#else
    char line[200];
    telemetryLine(line, sizeof(line));
    consoleLine(line);
#endif
  }
  (void)div25;

#if HAS_DONGLE_LINK
  if (!gWifiSsid[0]) {
    // Link tier -> telemetry profile; FTM sessions and radio ranges to the
    // navigation (dongle_link.cpp).
    // (Applied every 250 ms: the idle and power-save switches above set
    // their own profile, and this one has the last word.)
    static uint32_t lastProfileMs = 0;
    const tlm::Profile base = (gIdle || gPowerSave) ? tlm::PROFILE_SAVE : gBaseProfile;
    const tlm::Profile want = dongle::service(millis(), gFc, base, gPowerSave || gIdle, false);
    // A line for the dongle itself (channel width), sent straight away.
    if (const char* ctl = dongle::takeCtl()) sendTelemetryFrame(ctl, strlen(ctl), true);
    if (millis() - lastProfileMs >= 250) {
      lastProfileMs = millis();
      gTlmSched.setProfile(want);
      // Position as often as the channel budget allows (adaptive NAV).
      gTlmSched.setInterval(tlm::MSG_NAV, dongle::navInterval(millis(), want));
    }
  }
#endif

  pollTelemetry();

  ++gCycle;
  const uint32_t used = micros() - now;
  if (used > gMaxLoopUs) gMaxLoopUs = used;
  gCpuPct += (100.0f * used / gPeriodUs - gCpuPct) * 0.01f;
#if defined(ARDUINO_ARCH_ESP32)
  if (!gIdle && !gPowerSave && gCpuGov.update(millis(), used > gBusWaitUs ? used - gBusWaitUs : 0, gPeriodUs)) {
    setCpuFrequencyMhz(cpuMhzWanted(false, false));
    consoleLine(gCpuGov.boost() ? "CPU 240 MHz (loop load high)" : "CPU 160 MHz (loop load low again)");
  }
#endif
}
