// fc_types.h - Plain data types shared by the flight core, the board HAL and
// the PC simulator (through a C API). Keep these C-compatible (no classes,
// no pointers) so the Python simulator can mirror them with ctypes.
//
// ---------------------------------------------------------------------------
// SIGN CONVENTIONS (standard aerospace, see docs/conventions.md)
// ---------------------------------------------------------------------------
// Body axes (FRD): x forward (nose), y right (right wing), z down.
// Earth axes (NED): North, East, Down. Altitudes in this code are reported
// "up positive" for readability (altitude = -down).
// Angles:  roll  (phi)   > 0  right wing down
//          pitch (theta) > 0  nose up
//          yaw   (psi)   > 0  nose right (clockwise seen from above)
// Rates:   p, q, r are body rates about x, y, z (right-hand rule).
// Accelerometer: SPECIFIC FORCE in body FRD, m/s^2. Level and at rest the
//          reading is (0, 0, -9.81) because the sensor feels the ground
//          pushing UP (-z).
// Control-surface deflections (degrees), per standard convention:
//          elevator  > 0  trailing edge DOWN  -> nose-down pitching moment
//          aileron   > 0  (each surface) trailing edge DOWN on that surface
//                    combined aileron da = (right - left)/2, da > 0 rolls LEFT
//          rudder    > 0  trailing edge LEFT  -> nose-left yawing moment
// Normalised controller "effort" commands (-1..1) are pilot-style and are
// converted to the standard deflections in mixer.cpp:
//          roll  effort > 0  roll right   (right stick)
//          pitch effort > 0  nose up      (stick back)
//          yaw   effort > 0  nose right   (right pedal)
// ---------------------------------------------------------------------------
#ifndef FC_TYPES_H
#define FC_TYPES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FC_RC_CHANNELS 6

// Sensor snapshot handed to the flight core every control cycle.
// "*_new" flags mean "a fresh sample arrived since the last cycle".
// "*_ok" flags mean "the device is present and its data is plausible".
typedef struct FcSensorFrame {
  // IMU (required)
  float gyro[3];          // rad/s, body FRD
  float accel[3];         // m/s^2 specific force, body FRD
  uint8_t imu_ok;
  uint8_t imu_new;

  // Barometer (strongly recommended)
  float baro_pressure_pa;
  float baro_temp_c;
  uint8_t baro_ok;
  uint8_t baro_new;

  // Downward rangefinder (optional, used for take-off / flare / touchdown)
  float range_m;          // slant distance along body +z
  uint8_t range_ok;       // device healthy
  uint8_t range_new;
  uint8_t range_in_limits;// reading inside the sensor's valid min..max
  uint8_t range_paused;   // 1 = ranging stopped on purpose (high in cruise): not a failure

  // Pitot / differential pressure airspeed (optional)
  float diff_pressure_pa;
  uint8_t airspeed_ok;
  uint8_t airspeed_new;

  // Battery (current is optional: a Hall or shunt sensor on the main lead)
  float battery_v;
  uint8_t battery_ok;
  uint8_t current_ok;     // battery_a is measured
  float battery_a;        // A drawn from the pack (motor + avionics)

  // RC receiver (optional, PPM). Values in microseconds (1000..2000).
  uint16_t rc_us[FC_RC_CHANNELS];
  uint8_t rc_ok;          // fresh frames are arriving

  // Ground station / switches
  uint8_t mission_select; // 0..7 from DIP switches (or console)
  uint8_t arm_request;    // 1 while the ARM button/switch/command is active
  uint8_t _pad[2];

  // ---- Redundant sensors (all optional) ----
  // Backup IMU, mounted next to the main one with the same axes.
  float gyro2[3];         // rad/s, body FRD
  float accel2[3];        // m/s^2 specific force, body FRD
  uint8_t imu2_ok;
  uint8_t imu2_new;
  // Magnetometers, gauss, body FRD axes, raw (uncalibrated).
  // 1 = main, out on the tail boom; 2 = backup, inside the backup IMU.
  uint8_t mag1_ok;
  uint8_t mag1_new;
  float mag1[3];
  float mag2[3];
  uint8_t mag2_ok;
  uint8_t mag2_new;
  // Second barometer on the pitot tube (total pressure). With as_src = 1
  // airspeed comes from it minus the static barometer, and it stands in for
  // the static barometer if that one fails.
  uint8_t baro2_ok;
  uint8_t baro2_new;
  float baro2_pa;
  // Retractable gear servo position, read from the servo's potentiometer
  // wiper: raw ADC counts (0..4095). FC_GEAR_FB_NONE = no feedback wire
  // (the gear then counts as down gear_transit_s after the command).
  uint16_t gear_fb;
  uint8_t _pad2[2];
} FcSensorFrame;

#define FC_GEAR_FB_NONE 0xFFFFu

// Outputs computed by the flight core.
typedef struct FcOutputs {
  // Physical surface deflections in degrees, standard convention (see above)
  float aileron_left_deg;
  float aileron_right_deg;
  float elevator_deg;
  float rudder_deg;
  float throttle;         // 0..1 (0 whenever disarmed)
  // Same commands as servo / ESC pulse widths, ready for the HAL.
  uint16_t servo_us[5];   // order: AIL_L, AIL_R, ELEV, RUDDER, ESC
  uint8_t armed;
  uint8_t error_led;      // 1 = solid on
  uint8_t status_led;     // blink pattern state (1 = on this cycle)
  uint8_t gear_down;      // retractable gear command: 1 = down, 0 = up
  uint8_t _pad[2];
} FcOutputs;

// Mission IDs (selected by DIP switches before arming).
enum FcMission {
  FC_MISSION_NONE = 0,          // bench mode: sensors live, never arms
  FC_MISSION_CALIBRATE = 1,     // level/zero sensors, then stay disarmed
  FC_MISSION_TAXI = 2,          // taxi straight, stop, disarm
  FC_MISSION_CIRCUIT = 3,       // take-off -> level cruise -> land
  FC_MISSION_ORBIT = 4,         // take-off -> constant-bank orbit -> land
  FC_MISSION_TUNE = 5,          // take-off -> learn trims/gains (cal_mask) -> land
  FC_MISSION_PLAN = 6,          // take-off -> the points of the flight plan (flight_plan.h) -> land
  FC_MISSION_COUNT = 7
};

// Flight phases of the state machine.
enum FcPhase {
  FC_PHASE_BOOT = 0,
  FC_PHASE_CALIBRATING,
  FC_PHASE_DISARMED,
  FC_PHASE_ARMING,          // arm request held, waiting for hold time
  FC_PHASE_TAXI,
  FC_PHASE_TAKEOFF_ROLL,
  FC_PHASE_CLIMB,
  FC_PHASE_CRUISE,
  FC_PHASE_ORBIT,
  FC_PHASE_APPROACH,        // controlled descent toward the ground
  FC_PHASE_FLARE,
  FC_PHASE_ROLLOUT,
  FC_PHASE_RECOVERY,        // attitude upset recovery
  FC_PHASE_EMERGENCY_LAND,  // descending orbit (failsafe landing)
  FC_PHASE_GLIDE_FAILSAFE,  // IMU lost: motor off, surfaces at trim
  FC_PHASE_MANUAL,          // RC pilot override (pass-through)
  FC_PHASE_LANDED,
  FC_PHASE_TUNE,            // racetrack while learning trims and gains
  FC_PHASE_LINK_RECOVER,    // link lost while hand-flown: climb, head home, wait
  FC_PHASE_SEARCH,          // after the climb: fly where FTM can locate the ground dongle
  FC_PHASE_WAIT_READY,      // arm request accepted, motor off: waiting for the Pi etc., then the countdown
  FC_PHASE_PLAN,            // flying the points of the flight plan
  FC_PHASE_COUNT
};

enum FcFaultBits {
  FC_FAULT_NONE           = 0,
  FC_FAULT_IMU            = 1 << 0,
  FC_FAULT_BARO           = 1 << 1,
  FC_FAULT_RANGE          = 1 << 2,
  FC_FAULT_AIRSPEED       = 1 << 3,
  FC_FAULT_BATTERY_LOW    = 1 << 4,
  FC_FAULT_BATTERY_CRIT   = 1 << 5,
  FC_FAULT_RC_LOST        = 1 << 6,
  FC_FAULT_UPSET          = 1 << 7,
  FC_FAULT_TAKEOFF_ABORT  = 1 << 8,
  FC_FAULT_FLIGHT_TIME    = 1 << 9,
  FC_FAULT_CONFIG         = 1 << 10,
  FC_FAULT_NOT_LEVEL      = 1 << 11,
  FC_FAULT_LOW_ENERGY     = 1 << 12,  // elevator full nose-up, not climbing: stall risk
  FC_FAULT_IMU_BACKUP     = 1 << 13,  // flying on the backup IMU
  FC_FAULT_BARO_BACKUP    = 1 << 14,  // altitude from the pitot barometer
  FC_FAULT_MAG            = 1 << 15,  // no usable magnetometer (heading on gyro only)
  FC_FAULT_MOTOR          = 1 << 16,  // throttle up but no current: motor/ESC failed
  FC_FAULT_DISAGREE       = 1 << 17   // redundant sensors disagree
};

// Telemetry / status snapshot.
typedef struct FcStatus {
  uint32_t time_ms;
  uint32_t faults;          // FcFaultBits
  uint8_t phase;            // FcPhase
  uint8_t mission;          // FcMission latched at arming
  uint8_t airborne;
  uint8_t calibrated;
  float roll_deg, pitch_deg, yaw_deg;
  float roll_sp_deg, pitch_sp_deg;
  float altitude_m;         // fused, relative to take-off point, up +
  float altitude_sp_m;
  float agl_m;              // best height above ground (rangefinder if valid)
  float climb_rate_mps;     // up +
  float airspeed_mps;       // measured (or <0 when not available)
  float battery_v;
  float throttle;
  float loop_dt_ms;
} FcStatus;

#ifdef __cplusplus
}
#endif

#endif  // FC_TYPES_H
