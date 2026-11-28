// app.cpp - Board glue: reads sensors, runs the flight core at a fixed rate,
// drives servos/LEDs, logs, and provides a USB serial console.
//
// All flight logic lives in core/ (shared with the PC simulator); this file
// only moves data between the hardware and the core.
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

#include "board_config.h"
#include "core/events.h"
#include "core/fc_math.h"
#include "core/flight_controller.h"
#include "core/mixer.h"
#include "hal/airspeed_ms4525.h"
#include "hal/baro_bmp581.h"
#include "hal/imu_icm42688.h"
#include "hal/rangefinder_tfluna.h"
#include "hal/rc_ppm.h"
#include "hal/servo_out.h"
#include "hal/storage.h"

#if defined(ARDUINO_ARCH_AVR)
#include <avr/wdt.h>
#endif

namespace {

fc::FlightController gFc;
hal::ImuIcm42688 gImu;
hal::BaroBmp581 gBaro;
hal::RangefinderTfLuna gRange;
hal::AirspeedMs4525 gAirspeed;
hal::RcPpm gRc;
hal::ServoOut gServos;
hal::FlightLog gLog;

FcSensorFrame gFrame;
FcOutputs gOut;
bool gBaroPresent = false, gRangePresent = false, gAirspeedPresent = false;
bool gConsoleArm = false;
uint8_t gStoredMission = FC_MISSION_NONE;
bool gStream = false;       // print telemetry to the console at 10 Hz
bool gServoTest = false;
uint32_t gServoTestStartMs = 0;
uint32_t gCycle = 0;
uint32_t gNextCycleUs = 0;
uint32_t gMaxLoopUs = 0;
bool gWasArmed = false;
const uint32_t kPeriodUs = 1000000UL / CONTROL_RATE_HZ;

// --------------------------------------------------------------------------
// Event output: console + flight log
// --------------------------------------------------------------------------
void printTime(Print& out, uint32_t ms) {
  char buf[16];
  snprintf(buf, sizeof(buf), "[%5lu.%03lu] ", static_cast<unsigned long>(ms / 1000),
           static_cast<unsigned long>(ms % 1000));
  out.print(buf);
}

void onEvent(void*, uint32_t timeMs, fc::EventId id, float value) {
  char text[64];
  fc::eventText(id, text, sizeof(text));
  printTime(Serial, timeMs);
  const uint8_t lvl = fc::eventLevel(id);
  Serial.print(lvl == 2 ? F("ERROR ") : (lvl == 1 ? F("WARN  ") : F("")));
  Serial.print(text);
  Serial.print(' ');
  if (id == fc::EV_PHASE) {
    Serial.println(fc::phaseName(static_cast<uint8_t>(value)));
  } else {
    Serial.println(value, 3);
  }
#if HAS_FLASH_LOG
  if (gLog.active()) {
    char line[112];
    if (id == fc::EV_PHASE) {
      snprintf(line, sizeof(line), "#EVENT,%lu,%s %s",
               static_cast<unsigned long>(timeMs), text,
               fc::phaseName(static_cast<uint8_t>(value)));
    } else {
      snprintf(line, sizeof(line), "#EVENT,%lu,%s %.3f",
               static_cast<unsigned long>(timeMs), text,
               static_cast<double>(value));
    }
    gLog.line(line);
  }
#endif
}

// --------------------------------------------------------------------------
// Inputs
// --------------------------------------------------------------------------
float readBatteryVolts() {
#if defined(ARDUINO_ARCH_ESP32)
  const float pinV = analogReadMilliVolts(PIN_BATTERY) * 0.001f;
#else
  const float pinV = analogRead(PIN_BATTERY) * (5.0f / 1023.0f);
#endif
  return pinV * BATTERY_DIVIDER;
}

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
  gFrame.imu_new = gImu.read(gFrame.gyro, gFrame.accel) ? 1 : 0;
  gFrame.imu_ok = gImu.ok() ? 1 : 0;

  // Slower I2C sensors are staggered so no cycle reads them all.
  const uint32_t div50 = CONTROL_RATE_HZ / 50;   // 50 Hz
  const uint32_t div100 = CONTROL_RATE_HZ / 100; // 100 Hz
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

  if (gRangePresent && (gCycle % div100) == (div100 > 1 ? 1 : 0)) {
    float d;
    bool in;
    if (gRange.read(&d, &in)) {
      gFrame.range_m = d;
      gFrame.range_in_limits = in ? 1 : 0;
      gFrame.range_new = 1;
    }
  }
  gFrame.range_ok = (gRangePresent && gRange.ok()) ? 1 : 0;

  if (gAirspeedPresent && (gCycle % div50) == (div50 > 2 ? 2 : 0)) {
    float dp;
    if (gAirspeed.read(&dp)) {
      gFrame.diff_pressure_pa = dp;
      gFrame.airspeed_new = 1;
      // Zero the pitot during the first seconds after power-up (motor off).
      if (millis() < 4000) gAirspeed.accumulateZero(gAirspeed.lastRawPa());
    }
  }
  static bool zeroed = false;
  if (!zeroed && millis() >= 4000) {
    gAirspeed.finishZero();
    zeroed = true;
  }
  gFrame.airspeed_ok = (gAirspeedPresent && gAirspeed.ok() && zeroed) ? 1 : 0;

  if ((gCycle % div50) == 3 % (div50 ? div50 : 1)) {
    gFrame.battery_v = readBatteryVolts();
  }
  gFrame.battery_ok = gFrame.battery_v > 2.0f ? 1 : 0;

  gFrame.rc_ok = gRc.read(gFrame.rc_us, FC_RC_CHANNELS) ? 1 : 0;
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
  bool status = gOut.status_led != 0;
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
  const FcStatus& s = gFc.status();
  snprintf(buf, len,
           "%lu,%s,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.2f,%.2f,%.1f,%.2f,"
           "%.2f,%u,%u,%u,%u,%u,%lx,%.2f",
           static_cast<unsigned long>(s.time_ms), fc::phaseName(s.phase),
           gOut.armed, (double)s.roll_deg, (double)s.pitch_deg,
           (double)s.yaw_deg, (double)s.roll_sp_deg, (double)s.pitch_sp_deg,
           (double)s.altitude_m, (double)s.altitude_sp_m, (double)s.agl_m,
           (double)s.climb_rate_mps, (double)s.airspeed_mps,
           (double)s.battery_v, (double)s.throttle, gOut.servo_us[0],
           gOut.servo_us[1], gOut.servo_us[2], gOut.servo_us[3],
           gOut.servo_us[4], static_cast<unsigned long>(s.faults),
           (double)s.loop_dt_ms);
}

const char kTelemetryHeader[] =
    "t_ms,phase,armed,roll,pitch,yaw,roll_sp,pitch_sp,alt,alt_sp,agl,vz,"
    "airspeed,batt_v,throttle,us_ail_l,us_ail_r,us_elev,us_rud,us_esc,"
    "faults_hex,loop_ms";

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
// Console
// --------------------------------------------------------------------------
char gLine[64];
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
  Serial.print(F("loop max ")); Serial.print(gMaxLoopUs);
  Serial.print(F(" us of ")); Serial.println(kPeriodUs);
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
  Serial.println(F("  mission N        0 none,1 calib,2 taxi,3 circuit,4 orbit"));
  Serial.println(F("  arm yes | disarm bench arming (MOTOR WILL RUN!)"));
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
    }
  } else if (!strcmp(cmd, "arm")) {
    if (a1 && !strcmp(a1, "yes")) {
      gConsoleArm = true;
      Serial.println(F("arm requested - PROPELLER WILL SPIN after the warning"));
    } else {
      Serial.println(F("type 'arm yes' to confirm"));
    }
  } else if (!strcmp(cmd, "disarm")) {
    gConsoleArm = false;
    gFc.requestDisarm(false);
#if FC_PARAM_TABLE
  } else if (!strcmp(cmd, "params")) {
    for (int i = 0; i < fc::paramCount(); ++i) {
      float v = 0;
      fc::paramGet(gFc.params(), fc::paramName(i), &v);
      Serial.print(fc::paramName(i)); Serial.print(F(" = ")); Serial.print(v, 4);
      Serial.print(F("   # ")); Serial.println(fc::paramDescription(i));
    }
  } else if (!strcmp(cmd, "get") && a1) {
    float v;
    if (fc::paramGet(gFc.params(), a1, &v)) Serial.println(v, 4);
    else Serial.println(F("unknown parameter"));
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
    Serial.println(hal::saveParams(gFc.params()) ? F("saved") : F("save failed"));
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
    gLog.list(Serial);
  } else if (!strcmp(cmd, "dump") && a1) {
    if (armed) Serial.println(F("refused while armed"));
    else gLog.dump(Serial, atoi(a1));
  } else if (!strcmp(cmd, "erase")) {
    gLog.eraseAll(Serial);
#endif
  } else {
    Serial.println(F("unknown command - type help"));
  }
}

void pollConsole() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      gLine[gLineLen] = '\0';
      if (gLineLen) handleCommand(gLine);
      gLineLen = 0;
    } else if (gLineLen < sizeof(gLine) - 1) {
      gLine[gLineLen++] = c;
    }
  }
}

}  // namespace

// ==========================================================================
void setup() {
  Serial.begin(115200);
#if defined(ARDUINO_ARCH_AVR)
  wdt_disable();
#endif
  // Outputs first: put the ESC at "motor off" before anything else runs.
  const int8_t servoPins[hal::kMaxServos] = {
      PIN_SERVO_AIL_L, PIN_SERVO_AIL_R, PIN_SERVO_ELEV, PIN_SERVO_RUD, PIN_ESC};
  const uint16_t initialUs[hal::kMaxServos] = {1500, 1500, 1500, 1500, 1000};
  gServos.begin(servoPins, initialUs);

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

  delay(300);  // let sensors power up
  Serial.println();
  Serial.println(F("AircraftControl flight software - type 'help'"));

  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
#if defined(ARDUINO_ARCH_ESP32)
  Wire.setTimeOut(5);
#elif defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif

#if IMU_USE_SPI
  const bool imuOk = gImu.begin(IMU_CS_PIN);
#else
  const bool imuOk = gImu.begin(-1, 0x68);
#endif
  gBaroPresent = gBaro.begin();
  gRangePresent = gRange.begin();
  gAirspeedPresent = gAirspeed.begin();
  gRc.begin(PIN_PPM);

  Serial.print(F("IMU ")); Serial.print(imuOk ? F("ok") : F("NOT FOUND"));
  Serial.print(F("  baro ")); Serial.print(gBaroPresent ? F("ok") : F("-"));
  Serial.print(F("  rangefinder ")); Serial.print(gRangePresent ? F("ok") : F("-"));
  Serial.print(F("  airspeed ")); Serial.println(gAirspeedPresent ? F("ok") : F("-"));

  gFc.setEventSink(onEvent, nullptr);
  gFc.begin();
  if (hal::loadParams(gFc.params())) {
    gFc.applyParams();
    Serial.println(F("parameters loaded from flash"));
  }
  gStoredMission = hal::loadMission(FC_MISSION_NONE);
  gLog.begin();

  memset(&gFrame, 0, sizeof(gFrame));
  for (uint8_t i = 0; i < FC_RC_CHANNELS; ++i) gFrame.rc_us[i] = 1500;
  gNextCycleUs = micros();
#if defined(ARDUINO_ARCH_AVR)
  wdt_enable(WDTO_250MS);
#endif
}

void loop() {
  pollConsole();
  const uint32_t now = micros();
  if (static_cast<int32_t>(now - gNextCycleUs) < 0) return;  // not time yet
  gNextCycleUs += kPeriodUs;
  if (static_cast<int32_t>(now - gNextCycleUs) > static_cast<int32_t>(4 * kPeriodUs)) {
    gNextCycleUs = now + kPeriodUs;  // fell far behind: re-sync
  }
#if defined(ARDUINO_ARCH_AVR)
  wdt_reset();
#endif

  readSensors();
  gFc.update(gFrame, now, gOut);
  if (gServoTest && !gOut.armed) runServoTest();
  else applyOutputs();
  if (gOut.armed) gServoTest = false;

  // Console arm request is cleared once the flight has ended.
  if (gWasArmed && !gOut.armed) gConsoleArm = false;

  // Flight log: one file per armed flight, 25 Hz.
  if (gOut.armed && !gWasArmed) {
    gLog.startFlight();
    gLog.line(kTelemetryHeader);
  }
  if (!gOut.armed && gWasArmed) gLog.endFlight();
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
    Serial.println(line);
#endif
  }
  (void)div25;

  ++gCycle;
  const uint32_t used = micros() - now;
  if (used > gMaxLoopUs) gMaxLoopUs = used;
}
