// events.h - Flight events (mode changes, warnings, faults).
//
// Events are reported ONCE when they happen (never every loop - the rough
// draft flooded its log). Each event carries an id and one numeric value.
// Message text lives in flash on AVR so it costs no RAM.
#ifndef FC_EVENTS_H
#define FC_EVENTS_H

#include <stdint.h>

// X(id, level, "text")   level: 0 = info, 1 = warning, 2 = error
#define FC_EVENT_LIST(X)                                                 \
  X(EV_BOOT, 0, "flight core started")                                   \
  X(EV_PARAMS_INVALID, 2, "parameter check failed, code")                \
  X(EV_CALIB_START, 0, "calibrating - keep the aircraft still")          \
  X(EV_CALIB_MOVED, 1, "aircraft moved during calibration, restarting")  \
  X(EV_CALIB_DONE, 0, "calibration done, gyro bias dps")                 \
  X(EV_CALIB_NOT_LEVEL, 1, "aircraft not level during calibration, deg") \
  X(EV_ARM_REFUSED, 1, "arming refused, reason bits")                    \
  X(EV_ARMED, 0, "ARMED, mission")                                       \
  X(EV_DISARMED, 0, "disarmed")                                          \
  X(EV_PHASE, 0, "phase ->")                                             \
  X(EV_LIFTOFF, 0, "liftoff, airspeed/agl")                              \
  X(EV_TOUCHDOWN, 0, "touchdown, sink rate m/s")                         \
  X(EV_STOPPED, 0, "aircraft stopped")                                   \
  X(EV_TAKEOFF_ABORT, 2, "take-off aborted (not airborne in time)")     \
  X(EV_BATT_WARN, 1, "battery low, V")                                   \
  X(EV_BATT_CRIT, 2, "battery CRITICAL, landing now, V")                 \
  X(EV_IMU_FAIL, 2, "IMU failure")                                       \
  X(EV_IMU_OK, 0, "IMU recovered")                                       \
  X(EV_BARO_FAIL, 1, "barometer failure")                                \
  X(EV_RANGE_FAIL, 1, "rangefinder failure")                             \
  X(EV_AIRSPEED_FAIL, 1, "airspeed sensor failure")                      \
  X(EV_RC_LOST, 2, "RC signal lost during manual, failsafe landing")    \
  X(EV_MANUAL_ON, 0, "pilot override ON")                                \
  X(EV_MANUAL_OFF, 0, "pilot override OFF, failsafe landing")            \
  X(EV_UPSET, 2, "attitude upset, recovering, roll deg")                 \
  X(EV_UPSET_CLEARED, 0, "upset recovered")                              \
  X(EV_FLIGHT_TIME, 1, "max flight time reached, landing")               \
  X(EV_CEILING, 1, "altitude ceiling reached, m")                        \
  X(EV_MOVING_WHILE_PARKED, 1, "aircraft moving while it should be still") \
  X(EV_MISSION_DONE, 0, "mission complete")                              \
  X(EV_LOW_ENERGY, 2, "LOW ENERGY - stall risk, wings level + power")    \
  X(EV_LOW_ENERGY_CLEARED, 0, "low energy cleared")                     \
  X(EV_CRASH_DISARM, 2, "CRASH detected - motionless on the ground, disarmed") \
  X(EV_AVOID, 1, "AVOIDING obstacle (1 climb, 2 left, 3 right)")         \
  X(EV_AVOID_REFUSED, 1, "avoid refused: only in autonomous climb/cruise/orbit") \
  X(EV_AVOID_DONE, 0, "avoidance finished, back on course")              \
  X(EV_CAL_TRIM_DONE, 0, "in-flight cal: trims learned, roll")          \
  X(EV_CAL_THR_DONE, 0, "in-flight cal: cruise throttle")               \
  X(EV_CAL_ROLL_DONE, 0, "in-flight cal: roll gains scaled x")          \
  X(EV_CAL_PITCH_DONE, 0, "in-flight cal: pitch gains scaled x")        \
  X(EV_CAL_COMPLETE, 0, "in-flight calibration complete - save to keep") \
  X(EV_CAL_SPEED_DONE, 0, "in-flight cal: best cruise speed m/s")         \
  X(EV_ECO_ON, 0, "flying the tuned speed, m/s")                          \
  X(EV_ECO_OFF, 0, "airspeed not known well enough: fixed cruise throttle")  \
  X(EV_ECO_LOW, 1, "slow for this bank: climb power, m/s")               \
  X(EV_CAL_SPEED_NA, 1, "in-flight cal: airspeed not known well enough or no time left for the speed sweep, skipped") \
  X(EV_GLIDE_DOWN, 2, "GLIDING DOWN - motor off, circling down to land")  \
  X(EV_GLIDE_REFUSED, 1, "glide refused: not flying") \
  X(EV_IMU_BACKUP, 2, "main IMU failed - flying on the backup IMU") \
  X(EV_IMU_MAIN, 0, "back on the main IMU") \
  X(EV_IMU2_FAIL, 1, "backup IMU lost") \
  X(EV_IMU_DISAGREE, 1, "IMUs disagree - check both") \
  X(EV_BARO_BACKUP, 2, "static barometer lost - altitude from the pitot barometer") \
  X(EV_BARO2_FAIL, 1, "pitot barometer lost - no airspeed") \
  X(EV_MAG1_FAIL, 1, "boom magnetometer rejected") \
  X(EV_MAG2_FAIL, 1, "backup magnetometer rejected") \
  X(EV_MAG_NONE, 1, "no usable magnetometer - heading on the gyro only") \
  X(EV_MAG_OK, 0, "magnetometer heading in use") \
  X(EV_MAG_DISAGREE, 1, "magnetometers disagree on heading") \
  X(EV_MOTOR_FAIL, 2, "MOTOR FAILURE - no current at high throttle, gliding down") \
  X(EV_MAGCAL_START, 0, "compass calibration: turn the plane through every orientation") \
  X(EV_MAGCAL_DONE, 0, "compass calibration done - field strength gauss") \
  X(EV_MAGCAL_FAIL, 1, "compass calibration failed: not enough rotation") \
  X(EV_MAGMOT_START, 1, "compass motor test: propeller spins up - hold the plane") \
  X(EV_MAGMOT_DONE, 0, "compass motor test done - worst interference gauss/A") \
  X(EV_MAGMOT_ABORT, 1, "compass motor test stopped") \
  X(EV_ASZERO_DONE, 0, "airspeed zeroed - offset Pa") \
  X(EV_RUNWAY_SHORT, 2, "arming refused: runway too short - needs m") \
  X(EV_TO_SPEEDS, 0, "take-off roll: rotate at VR m/s") \
  X(EV_V1, 0, "V1 - past this the runway left may not stop the plane, m/s") \
  X(EV_V2, 0, "V2 - safe climb speed reached, m/s") \
  X(EV_TO_WEAK_ACCEL, 2, "take-off aborted: acceleration too low (ratio)") \
  X(EV_TO_NO_CURRENT, 2, "take-off aborted: motor gives no current") \
  X(EV_LAND_RECIPROCAL, 0, "landing the other way: tailwind on the take-off heading, m/s") \
  X(EV_TO_VEER, 2, "take-off aborted: veering off the runway, deg") \
  X(EV_RUNWAY_END, 1, "runway length passed before lift-off, m") \
  X(EV_GEAR_UP, 0, "gear up") \
  X(EV_GEAR_DOWN, 0, "gear down and locked") \
  X(EV_GEAR_UNSAFE, 2, "GEAR NOT DOWN - going around, attempt") \
  X(EV_GEAR_BELLY, 2, "gear still not down - landing on the belly, motor off") \
  X(EV_GEAR_AUTO_DOWN, 1, "gear lowered automatically: low and descending") \
  X(EV_GEAR_JAM, 2, "gear jammed going up (% of travel): lowered, stays down") \
  X(EV_GEAR_CAL, 0, "gear feedback calibrated, travel in ADC counts (0 = failed)") \
  X(EV_BRAKE, 0, "braking: reverse thrust from m/s") \
  X(EV_FBW_MODE, 0, "manual flying: 0 direct, 1 stabilized") \
  X(EV_RANGE_DISAGREE, 1, "rangefinder disagrees with the barometer - ignored, m") \
  X(EV_RANGE_AGREE, 0, "rangefinder agrees with the barometer again") \
  X(EV_ASZERO_SKIPPED, 1, "airspeed re-zero at arming skipped (wind or drift), Pa") \
  X(EV_AIR_RESTART, 2, "FLIGHT COMPUTER RESTARTED IN THE AIR - gliding down") \
  X(EV_BRAKE_STOPPED, 0, "braking stopped: the plane is still")                \
  X(EV_PI_READY, 0, "Pi ready, VIO mode")                                          \
  X(EV_PI_LOST, 1, "Pi not answering")                                             \
  X(EV_NAV_VIO, 0, "navigation: VIO tracking, features")                           \
  X(EV_NAV_DR, 1, "navigation: VIO lost, dead reckoning, position sd m")           \
  X(EV_NAV_LOST, 2, "navigation: position uncertain, sd m")                        \
  X(EV_VIO_NOT_READY, 1, "arming refused: VIO required (vio_enable 2) and not ready") \
  X(EV_TO_NO_HEIGHT, 2, "take-off aborted: no barometer and no VIO height")         \
  X(EV_VIO_HEIGHT, 1, "no barometer: flying on VIO height, m")                    \
  X(EV_PI_UNDERVOLT, 1, "Pi under-voltage: check its 5 V supply")                  \
  X(EV_PI_HOT, 1, "Pi hot: VIO stepped down to light, 15 fps, deg C") \
  X(EV_LINK_RECOVER, 2, "LINK LOST while hand-flown: climbing and heading home, waiting s") \
  X(EV_LINK_BACK, 0, "link back: still heading home; take control again, or it orbits and lands") \
  X(EV_LINK_GIVE_UP, 2, "link not back: failsafe landing") \
  X(EV_HOME_DOUBT, 1, "flying home but the radio range grows: position doubtful, holding here") \
  X(EV_DONGLE_LOCK, 0, "ground dongle located, m from the take-off point") \
  X(EV_DONGLE_RECHECK, 1, "ranges disagree with the plane: correcting it, checking the dongle's position") \
  X(EV_DONGLE_KEPT, 0, "dongle position checked and kept, sd m") \
  X(EV_DONGLE_MOVED, 1, "dongle position was wrong: corrected, m moved") \
  X(EV_FENCE, 2, "GEOFENCE: outside the boundary - flying back (pilot: release manual, then take it again), m") \
  X(EV_FENCE_BACK, 0, "back inside the geofence: hand-off orbit, take control again") \
  X(EV_SEARCH, 0, "searching for the ground station: circle radius, m (0 = holding a range band)") \
  X(EV_SEARCH_DONE, 0, "search over, mission next: 1 = ground station located, 0 = time up") \
  X(EV_REACH_BACK, 1, "near the edge of FTM ranging: turning back, m") \
  X(EV_REACH_SHORT, 1, "FTM ranging reaches less far than set: reach now, m") \
  X(EV_DONGLE_FIT_DOUBT, 1, "FTM rings cross away from the located dongle for 10 s: checking it, m apart") \
  X(EV_READY_WAIT, 0, "waiting until everything is ready, motor off - missing bits") \
  X(EV_READY_COUNTDOWN, 0, "TAKE-OFF COUNTDOWN - keep clear of the propeller, s") \
  X(EV_CANCEL_RELEASED, 1, "take-off cancelled: disarmed") \
  X(EV_CANCEL_LINK, 1, "take-off cancelled: ground link lost") \
  X(EV_CANCEL_MOVED, 1, "take-off cancelled: the plane was moved") \
  X(EV_CANCEL_NOT_READY, 1, "take-off cancelled: no longer ready, missing bits") \
  X(EV_READY_TIMEOUT, 1, "arming gave up: not ready in time, missing bits") \
  X(EV_READY_OVERRIDE, 1, "OVERRIDE: going without waiting, missing bits") \
  X(EV_NR_PI, 1, "not ready: Pi (camera navigation), its mode bits") \
  X(EV_NR_RANGE, 1, "not ready: rangefinder not reading the ground") \
  X(EV_NR_GEAR, 1, "not ready: landing gear not confirmed down") \
  X(EV_NR_LINK, 1, "not ready: ground link, 1 lost 2 poor") \
  X(EV_LOG_WARN, 1, "flight log not working - flying without it") \
  X(EV_LAND_GUIDED, 0, "landing by position, 1 take-off point 2 runway:") \
  X(EV_LAND_TIMED, 1, "landing on headings and timers: position not good enough, m") \
  X(EV_LAND_UNSEEN, 1, "going around: the camera has not recognised the runway") \
  X(EV_LAND_AROUND, 1, "going around: not lined up with the runway, m off") \
  X(EV_RWY_WAIT, 1, "circling: waiting for the runway to be found or confirmed") \
  X(EV_RWY_SEEN, 0, "camera has learned the runway (width, m)") \
  X(EV_RWY_PLAIN, 1, "camera cannot tell the runway from its surroundings: landing by position") \
  X(EV_RWY_OK, 0, "runway confirmed: landing there") \
  X(EV_GLIDE_HOME, 1, "gliding to land; 1 runway 2 take-off point 3 beside the dongle:") \
  X(EV_GLIDE_SHORT, 1, "nothing in glide range: circling down; height missing, m") \
  X(EV_BATT_REACH, 2, "battery CRITICAL: flying on up to 20 s to get a landing place into glide range; height missing, m") \
  X(EV_BOUNCE, 1, "bounced: flaring again, height m") \
  X(EV_PLAN_NONE, 1, "no flight plan on the plane, or it does not fit its limits: send it again") \
  X(EV_PLAN_NO_COMPASS, 1, "a flight plan needs a calibrated compass") \
  X(EV_PLAN_NO_RANGING, 1, "a flight plan needs FTM ranging and the dongle search (ftm_mode, ftm_acquire_s)") \
  X(EV_PLAN_START, 0, "flight plan: starting, points") \
  X(EV_PLAN_POINT, 0, "flight plan: passed point") \
  X(EV_PLAN_CIRCLE, 0, "flight plan: circling at point") \
  X(EV_PLAN_SKIP, 1, "flight plan: could not fly to it, left out point") \
  X(EV_PLAN_DONE, 0, "flight plan complete: landing, points") \
  X(EV_PLAN_ENDED, 1, "flight plan ended early: landing, reason") \
  X(EV_RETURN, 0, "return: ending the flight and landing") \
  X(EV_RETURN_NO, 1, "return refused: not flying, or landing already") \
  X(EV_NOFLY_TURN, 0, "turning away from no-fly area") \
  X(EV_NOFLY_IN, 1, "INSIDE no-fly area") \
  X(EV_NOFLY_BLIND, 1, "no-fly areas NOT watched: position or dongle not known")

namespace fc {

enum EventId {
#define FC_X_EVENT_ID(id, level, text) id,
  FC_EVENT_LIST(FC_X_EVENT_ID)
#undef FC_X_EVENT_ID
  EV_COUNT
};

typedef void (*EventSink)(void* ctx, uint32_t timeMs, EventId id,
                          float value);

uint8_t eventLevel(EventId id);
// Copies the event text into buf (always NUL terminated).
void eventText(EventId id, char* buf, uint8_t len);
const char* phaseName(uint8_t phase);  // short, stored in RAM-cheap form

}  // namespace fc

#endif  // FC_EVENTS_H
