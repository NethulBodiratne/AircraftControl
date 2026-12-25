// params.h - Every tunable number in one place.
//
// Defaults are tuned for the simulated 1 m-span "trainer3d" airframe in
// sim/jsbsim. Re-tune gains for the real aircraft in the simulator FIRST
// (after updating the sim model with your measured mass, wing area and CG),
// then confirm with careful flight tests.
//
// Units: SI (m, s, m/s, V). Angles are in DEGREES here for readability and
// are converted once inside the controller. "Effort" means a normalised
// control command in -1..1 (see fc_types.h).
//
// The list is an X-macro so the struct, the defaults, the allowed ranges and
// the name table used by the serial console / simulator can never get out of
// sync:  X(name, default, min, max, "description")
#ifndef FC_PARAMS_H
#define FC_PARAMS_H

#include <stdint.h>

#define FC_PARAM_LIST(X)                                                      \
  /* ---- Control surface travel and servo calibration ---- */               \
  X(ail_max_deg, 20.0f, 5.0f, 35.0f, "max deflection of each aileron")        \
  X(elev_max_deg, 20.0f, 5.0f, 35.0f, "max elevator deflection")              \
  X(rud_max_deg, 25.0f, 5.0f, 40.0f, "max rudder deflection")                 \
  X(servo_us_per_deg, 10.0f, 2.0f, 30.0f, "servo pulse per degree")          \
  X(srv_trim_ail_l_us, 1500.0f, 1200.0f, 1800.0f, "left aileron neutral")    \
  X(srv_trim_ail_r_us, 1500.0f, 1200.0f, 1800.0f, "right aileron neutral")   \
  X(srv_trim_elev_us, 1500.0f, 1200.0f, 1800.0f, "elevator neutral")         \
  X(srv_trim_rud_us, 1500.0f, 1200.0f, 1800.0f, "rudder neutral")            \
  X(srv_rev_ail_l, 0.0f, 0.0f, 1.0f, "1 = reverse left aileron servo")        \
  X(srv_rev_ail_r, 0.0f, 0.0f, 1.0f, "1 = reverse right aileron servo")       \
  X(srv_rev_elev, 0.0f, 0.0f, 1.0f, "1 = reverse elevator servo")             \
  X(srv_rev_rud, 0.0f, 0.0f, 1.0f, "1 = reverse rudder servo")                \
  X(esc_min_us, 1000.0f, 800.0f, 1300.0f, "ESC pulse = motor off")            \
  X(esc_max_us, 2000.0f, 1700.0f, 2200.0f, "ESC pulse = full power")          \
  /* ---- Attitude limits ---- */                                            \
  X(roll_max_deg, 35.0f, 10.0f, 50.0f, "bank limit in normal flight")         \
  X(pitch_max_deg, 20.0f, 5.0f, 35.0f, "nose-up pitch limit")                 \
  X(pitch_min_deg, -15.0f, -30.0f, -2.0f, "nose-down pitch limit")            \
  X(plan_bank_deg, 40.0f, 20.0f, 45.0f, "bank in the turns of a flight plan")    \
  X(upset_roll_deg, 60.0f, 30.0f, 90.0f, "bank that triggers recovery")       \
  X(upset_pitch_deg, 40.0f, 20.0f, 80.0f, "pitch that triggers recovery")     \
  /* ---- Inner (attitude) loops ---- */                                     \
  X(roll_kp, 1.6f, 0.0f, 10.0f, "aileron effort per rad bank error")         \
  X(roll_ki, 0.15f, 0.0f, 5.0f, "roll integral gain")                         \
  X(roll_kd, 0.10f, 0.0f, 2.0f, "aileron effort per rad/s roll rate")         \
  X(pitch_kp, 1.6f, 0.0f, 10.0f, "elevator effort per rad pitch error")      \
  X(pitch_ki, 0.40f, 0.0f, 5.0f, "pitch integral gain")                       \
  X(pitch_kd, 0.12f, 0.0f, 2.0f, "elevator effort per rad/s pitch rate")      \
  X(pitch_trim_deg, 2.0f, -5.0f, 10.0f, "pitch attitude for level cruise")    \
  X(yaw_kd, 0.80f, 0.0f, 5.0f, "rudder effort per rad/s yaw-rate error")      \
  X(steer_kp, 1.5f, 0.0f, 10.0f, "ground steering per rad heading error")    \
  X(hdg_kp, 1.0f, 0.0f, 5.0f, "bank (rad) per rad of heading error")         \
  /* ---- Outer (altitude / speed) loops ---- */                             \
  X(alt_kp, 0.8f, 0.05f, 3.0f, "climb-rate demand per m altitude error")      \
  X(climb_max_mps, 2.0f, 0.3f, 6.0f, "max commanded climb rate")              \
  X(sink_max_mps, 1.5f, 0.3f, 6.0f, "max commanded sink rate")                \
  X(vz_kp, 0.15f, 0.0f, 1.0f, "pitch rad per m/s climb-rate error")           \
  X(vz_ki, 0.04f, 0.0f, 1.0f, "climb-rate integral gain")                     \
  X(cruise_speed_mps, 12.0f, 5.0f, 30.0f, "cruise airspeed (pitot fitted)")   \
  X(spd_kp, 0.08f, 0.0f, 1.0f, "throttle per m/s airspeed error")             \
  X(spd_ki, 0.03f, 0.0f, 1.0f, "airspeed integral gain")                      \
  X(thr_cruise, 0.50f, 0.1f, 1.0f, "cruise throttle (no pitot)")              \
  X(eco, 1.0f, 0.0f, 1.0f, "find and fly the best-range speed by itself (search, orbit, waiting for the link, flight plans): 0 = fixed throttle") \
  X(eco_margin, 1.3f, 1.15f, 2.0f, "slowest the tuned speed may be, x the stall speed in the bank flown (more in gusts)") \
  X(thr_climb, 0.85f, 0.2f, 1.0f, "climb throttle")                           \
  X(thr_approach, 0.25f, 0.0f, 0.8f, "approach throttle")                     \
  X(thr_taxi, 0.18f, 0.0f, 0.5f, "taxi throttle")                             \
  X(thr_slew_per_s, 0.8f, 0.1f, 5.0f, "max throttle change per second")       \
  /* ---- Take-off ---- */                                                   \
  X(rotate_speed_mps, 9.0f, 4.0f, 25.0f, "rotate airspeed (pitot fitted)")    \
  X(rotate_time_s, 1.5f, 0.5f, 10.0f, "rotate after this time (no pitot)")   \
  X(takeoff_pitch_deg, 10.0f, 3.0f, 20.0f, "pitch for rotation/climb-out")    \
  X(liftoff_agl_m, 0.5f, 0.1f, 3.0f, "height that counts as airborne")        \
  X(takeoff_abort_s, 10.0f, 2.0f, 30.0f, "abort if not airborne by then")    \
  /* ---- Mission ---- */                                                    \
  X(target_alt_m, 8.0f, 2.0f, 60.0f, "cruise/orbit altitude")                 \
  X(cruise_time_s, 20.0f, 1.0f, 300.0f, "level flight duration")              \
  X(orbit_bank_deg, 20.0f, 5.0f, 35.0f, "orbit bank angle")                   \
  X(orbit_time_s, 30.0f, 1.0f, 300.0f, "orbit duration")                      \
  X(search_alt_m, 0.0f, 0.0f, 60.0f, "lowest height for the dongle search and the orbit's circles, m (0 = target_alt_m; set it above the trees on a field that has them)") \
  X(orbit_r_m, 50.0f, 30.0f, 200.0f, "orbit radius round the located ground dongle (or the take-off point), m") \
  X(taxi_time_s, 5.0f, 1.0f, 60.0f, "taxi duration")                          \
  X(tune_time_s, 100.0f, 20.0f, 300.0f, "max time of the in-flight calibration") \
  X(tune_leg_s, 12.0f, 4.0f, 30.0f, "straight leg length while calibrating")   \
  /* ---- In-flight calibration (see inflight_cal.h) ---- */                 \
  X(cal_mask, 0.0f, 0.0f, 31.0f, "learn in flight: 1 trim 2 throttle 4 roll 8 pitch 16 cruise speed") \
  X(cruise_obj, 0.0f, 0.0f, 1.0f, "best cruise speed for: 0 range (distance), 1 endurance (time)") \
  X(cal_spd_lo, 0.8f, 0.5f, 1.0f, "cruise-speed sweep: lowest speed / cruise speed") \
  X(cal_spd_hi, 1.35f, 1.0f, 2.0f, "cruise-speed sweep: highest speed / cruise speed") \
  X(trim_roll, 0.0f, -0.3f, 0.3f, "aileron trim (effort, learned)")          \
  X(trim_pitch, 0.0f, -0.3f, 0.3f, "elevator trim (effort, learned)")        \
  X(ref_roll_eff, 2.4f, 0.1f, 50.0f, "roll rate per effort the gains suit")   \
  X(ref_pitch_eff, 2.7f, 0.1f, 50.0f, "pitch rate per effort the gains suit") \
  /* ---- Landing ---- */                                                    \
  X(land_at, 1.0f, 0.0f, 2.0f, "land: 0 on headings and timers, 1 at this flight's take-off point, 2 on the runway the ground station names") \
  X(land_aim_m, 1.6f, 0.0f, 20.0f, "touchdown aimed this far past the runway's first edge, m (a little more in wind)") \
  X(tail_edge_m, 0.65f, 0.0f, 5.0f, "main wheels to the runway's first edge when lined up for take-off, m (tail wheel on the edge)") \
  X(land_vtd, 1.06f, 1.0f, 1.5f, "airspeed aimed at for touchdown, x stall speed") \
  X(land_vapp, 1.2f, 1.1f, 2.0f, "airspeed on the final approach, x stall speed") \
  X(runway_margin, 0.25f, 0.0f, 2.0f, "runway wanted beyond the take-off distance, as a fraction of it") \
  X(land_sink_mps, 0.5f, 0.15f, 0.9f, "sink rate at touchdown on the runway, m/s: slower floats and scatters, the legs take 0.9") \
  X(land_round_s, 2.0f, 0.3f, 5.0f, "round-out from the glide path to land_sink_mps, s") \
  X(land_slope, 0.08f, 0.03f, 0.2f, "glide path to the runway, m down per m (guided landing)") \
  X(approach_sink_mps, 0.8f, 0.2f, 3.0f, "descent rate on approach")          \
  X(approach_pitch_deg, -1.0f, -8.0f, 5.0f, "pitch held while descending")   \
  X(sink_thr_kp, 0.15f, 0.0f, 1.0f, "throttle per m/s sink-rate error")      \
  X(sink_thr_ki, 0.08f, 0.0f, 1.0f, "sink-rate throttle integral gain")      \
  X(flare_agl_m, 0.9f, 0.2f, 3.0f, "flare start height")                      \
  X(flare_sink_mps, 0.25f, 0.0f, 1.5f, "descent rate during flare")           \
  X(flare_pitch_deg, 9.0f, 0.0f, 15.0f, "max pitch in flare")                 \
  X(touchdown_agl_m, 0.12f, 0.02f, 0.5f, "AGL that means wheels down")        \
  X(range_mount_m, 0.10f, 0.0f, 0.5f, "rangefinder height when on wheels")   \
  X(range_dx_m, 0.14f, -0.5f, 0.5f, "rangefinder distance ahead of the main wheels") \
  X(main_half_track_m, 0.095f, 0.0f, 0.3f, "half the main-wheel track") \
  /* ---- Obstacle avoidance ("avoid" command from the ground station) ---- */ \
  X(avoid_climb_m, 10.0f, 2.0f, 40.0f, "extra height for an 'avoid climb'")   \
  X(avoid_turn_deg, 45.0f, 10.0f, 120.0f, "heading change for 'avoid left/right'") \
  X(avoid_time_s, 8.0f, 2.0f, 30.0f, "how long an avoidance lasts")            \
  X(avoid_bank_deg, 35.0f, 10.0f, 50.0f, "bank angle of an avoidance turn")    \
  X(avoid_climb_mps, 3.0f, 0.5f, 8.0f, "climb rate allowed for 'avoid climb'") \
  /* ---- Sensor calibration ---- */                                         \
  X(batt_scale, 1.0f, 0.5f, 2.0f, "battery voltage calibration factor")       \
  /* ---- Safety ---- */                                                     \
  X(batt_warn_v, 10.5f, 3.0f, 30.0f, "battery warning (3S ~3.5 V/cell)")      \
  X(batt_crit_v, 9.9f, 3.0f, 30.0f, "battery critical -> land now")           \
  X(batt_r_ohm, 0.05f, 0.0f, 0.5f, "pack + wiring resistance: warnings use V + I x R (sag compensation)") \
  X(max_flight_s, 180.0f, 10.0f, 1800.0f, "land after this flight time")      \
  X(max_alt_m, 30.0f, 3.0f, 120.0f, "altitude ceiling")                       \
  X(efail_bank_deg, 15.0f, 5.0f, 30.0f, "bank of failsafe descending orbit")  \
  X(glide_failsafe, 1.0f, 0.0f, 1.0f, "failsafe landing: 1 glide with the motor off, 0 powered descent") \
  X(glide_speed_mps, 11.0f, 5.0f, 30.0f, "airspeed held by pitch while gliding (pitot fitted)") \
  X(glide_pitch_deg, -3.0f, -12.0f, 5.0f, "pitch held while gliding without a pitot") \
  X(glide_ld, 9.0f, 3.0f, 25.0f, "glide ratio, motor off: m forward per m down in still air (corrected during a glide)") \
  X(glide_home, 1.0f, 0.0f, 1.0f, "motor off: 1 = glide to the runway, the take-off point or beside the dongle if in reach, 0 = circle down") \
  X(power_save, 0.0f, 0.0f, 1.0f, "1 = poll slow sensors and send telemetry at minimum rates") \
  X(as_src, 0.0f, 0.0f, 1.0f, "airspeed from: 0 differential sensor, 1 pitot barometer minus static barometer") \
  X(as_zero_pa, 0.0f, -2000.0f, 2000.0f, "pitot minus static barometer at zero airspeed (aszero)") \
  X(motor_fail_a, 1.0f, 0.0f, 20.0f, "motor failure: below this current at high throttle (0 = off)") \
  /* ---- Fly-by-wire (manual flying through the flight controller) ---- */ \
  X(fbw_mode, 1.0f, 0.0f, 1.0f, "manual: 0 direct (sticks move the surfaces), 1 stabilized") \
  X(fbw_bank_max_deg, 40.0f, 10.0f, 60.0f, "stabilized: bank at full roll stick") \
  X(fbw_pitch_max_deg, 18.0f, 5.0f, 30.0f, "stabilized: highest nose-up attitude") \
  X(fbw_pitch_min_deg, -20.0f, -40.0f, -5.0f, "stabilized: lowest nose-down attitude") \
  X(fbw_expo, 0.3f, 0.0f, 0.9f, "stick expo: softer around the centre") \
  /* ---- Take-off performance: V1, VR, V2 ---- */ \
  X(vspeeds_auto, 1.0f, 0.0f, 1.0f, "1 = compute V1/VR/V2 from the runway and aircraft data") \
  X(runway_length_m, 0.0f, 0.0f, 1000.0f, "usable runway length; 0 = not known: the shortest this plane may use (take-off distance + runway_margin)") \
  X(runway_mu, 0.05f, 0.01f, 0.4f, "rolling resistance: 0.03 smooth, 0.05 hard, 0.1 short grass") \
  X(mass_kg, 0.95f, 0.1f, 20.0f, "take-off mass (0.95 expected; weigh the finished plane)") \
  X(wing_area_m2, 0.29f, 0.02f, 5.0f, "wing area") \
  X(cl_max, 1.1f, 0.5f, 2.0f, "maximum lift coefficient") \
  X(cd0, 0.05f, 0.01f, 0.3f, "drag coefficient on the ground roll") \
  X(static_thrust_n, 7.5f, 0.5f, 100.0f, "static thrust at take-off throttle") \
  X(prop_speed_mps, 25.0f, 5.0f, 100.0f, "airspeed at which the propeller stops pulling") \
  /* ---- Landing gear ---- */ \
  X(gear_type, 1.0f, 0.0f, 2.0f, "0 none (hand launch), 1 fixed, 2 retractable") \
  X(gear_transit_s, 2.0f, 0.3f, 10.0f, "retractable gear: travel time up or down") \
  X(gear_up_agl_m, 6.0f, 2.0f, 50.0f, "retract above this height after take-off") \
  X(ina_shunt_mohm, 2.0f, 0.1f, 100.0f, "INA226 current sensor shunt, milliohm (R002 = 2)") \
  X(pi_off_s, 120.0f, 0.0f, 3600.0f, "switch the Pi off after this long in ground idle (0 = never)") \
  X(pi_hold_s, 600.0f, 30.0f, 3600.0f, "choosing a mission or 'prepare' keeps the Pi on this long without a flight") \
  X(ready_wait_s, 60.0f, 5.0f, 300.0f, "arming waits at most this long for the Pi, rangefinder, gear and link") \
  X(arm_countdown_s, 5.0f, 1.5f, 30.0f, "countdown between everything ready and the motor starting") \
  X(gear_fb_up, 0.0f, 0.0f, 4095.0f, "retractable gear: servo feedback reading with the gear up (0 = not calibrated)") \
  X(gear_fb_down, 0.0f, 0.0f, 4095.0f, "retractable gear: servo feedback reading with the gear down") \
  /* ---- Braking on the ground: reverse thrust and spoilers ---- */ \
  X(esc_3d, 0.0f, 0.0f, 1.0f, "1 = bidirectional (3D) ESC: centre pulse = stop, below = reverse") \
  X(brake_rev, 1.0f, 0.0f, 1.0f, "most reverse throttle used to brake on the ground (needs esc_3d)") \
  X(brake_mps2, 1.5f, 0.0f, 10.0f, "braking after a landing, m/s2: no harder than this unless the runway needs it (0 = always full)") \
  X(brake_stop_frac, 0.8f, 0.3f, 0.95f, "after a landing, stop within this part of the runway") \
  X(brake_spoiler_deg, 30.0f, 0.0f, 30.0f, "both ailerons up while braking: dumps lift, adds drag") \
  X(tail_dragger, 1.0f, 0.0f, 1.0f, "1 = tail wheel (mains ahead of the CG), 0 = nose wheel") \
  X(flare_tau_s, 0.9f, 0.2f, 3.0f, "flare: sink rate = height / tau (exponential flare)") \
  X(baro_flare_sink_mps, 0.45f, 0.2f, 1.0f, "flare on the barometer only (no rangefinder): never sink slower than this") \
  X(mag_use, 1.0f, 0.0f, 1.0f, "use the magnetometers for heading once calibrated") \
  X(mag_field, 0.0f, 0.0f, 2.0f, "Earth field strength after calibration, gauss (0 = not calibrated)") \
  X(mag_decl_deg, 0.0f, -180.0f, 180.0f, "magnetic declination added to the heading") \
  X(mag_gain, 0.1f, 0.0f, 2.0f, "heading correction rate from the magnetometer, 1/s") \
  X(mag1_ox, 0.0f, -2.0f, 2.0f, "boom magnetometer hard-iron offset x, gauss") \
  X(mag1_oy, 0.0f, -2.0f, 2.0f, "boom magnetometer hard-iron offset y") \
  X(mag1_oz, 0.0f, -2.0f, 2.0f, "boom magnetometer hard-iron offset z") \
  X(mag1_sx, 1.0f, 0.2f, 5.0f, "boom magnetometer scale x (soft iron)") \
  X(mag1_sy, 1.0f, 0.2f, 5.0f, "boom magnetometer scale y") \
  X(mag1_sz, 1.0f, 0.2f, 5.0f, "boom magnetometer scale z") \
  X(mag1_cx, 0.0f, -0.1f, 0.1f, "boom magnetometer current interference x, gauss per A") \
  X(mag1_cy, 0.0f, -0.1f, 0.1f, "boom magnetometer current interference y") \
  X(mag1_cz, 0.0f, -0.1f, 0.1f, "boom magnetometer current interference z") \
  X(mag2_ox, 0.0f, -2.0f, 2.0f, "backup magnetometer hard-iron offset x, gauss") \
  X(mag2_oy, 0.0f, -2.0f, 2.0f, "backup magnetometer hard-iron offset y") \
  X(mag2_oz, 0.0f, -2.0f, 2.0f, "backup magnetometer hard-iron offset z") \
  X(mag2_sx, 1.0f, 0.2f, 5.0f, "backup magnetometer scale x") \
  X(mag2_sy, 1.0f, 0.2f, 5.0f, "backup magnetometer scale y") \
  X(mag2_sz, 1.0f, 0.2f, 5.0f, "backup magnetometer scale z") \
  X(mag2_cx, 0.0f, -0.1f, 0.1f, "backup magnetometer current interference x, gauss per A") \
  X(mag2_cy, 0.0f, -0.1f, 0.1f, "backup magnetometer current interference y") \
  X(mag2_cz, 0.0f, -0.1f, 0.1f, "backup magnetometer current interference z") \
  X(curr_scale, 40.0f, 1.0f, 500.0f, "current sensor: A per volt at the pin") \
  X(curr_offset_v, 0.33f, 0.0f, 3.3f, "current sensor: pin voltage at 0 A") \
  X(arm_hold_s, 1.0f, 0.2f, 5.0f, "arm input hold time")                      \
  /* ---- Estimators ---- */                                                 \
  X(att_kp, 1.0f, 0.0f, 10.0f, "attitude filter accel trust")                 \
  X(att_ki, 0.02f, 0.0f, 1.0f, "attitude filter gyro-bias learning")          \
  X(alt_baro_kpos, 1.5f, 0.0f, 10.0f, "altitude filter baro position gain")   \
  X(alt_baro_kvel, 0.6f, 0.0f, 10.0f, "altitude filter baro velocity gain")  \
  /* ---- Visual-inertial navigation (Pi Zero, pi/vio) ---- */               \
  X(vio_enable, 1.0f, 0.0f, 2.0f, "VIO: 0 off (Pi camera never on), 1 use when available, 2 required to arm") \
  X(vio_quality, 0.0f, 0.0f, 2.0f, "VIO settings: 0 light (least power), 1 medium, 2 auto (medium only when features are few)") \
  X(vio_min_features, 15.0f, 4.0f, 200.0f, "VIO frames with fewer tracked features are not used") \
  X(vio_timeout_ms, 500.0f, 100.0f, 5000.0f, "no usable VIO for this long = VIO lost") \
  X(vio_max_pos_sd_m, 45.0f, 2.0f, 500.0f, "navigation position uncertainty above this = position lost") \
  X(vio_use_alt, 1.0f, 0.0f, 1.0f, "1 = fly on VIO height when no barometer is working") \
  X(mag_blend_tau_s, 120.0f, 1.0f, 3600.0f, "time constant of the compass pull on the VIO heading") \
  X(pi_baud, 460800.0f, 115200.0f, 921600.0f, "Pi link UART speed (restart to apply)") \
  /* airspeed model (no pitot) and radio ranging to the ground dongle */ \
  X(cd0_air, 0.04f, 0.01f, 0.25f, "drag coefficient in flight, starting value (learned while VIO is on)") \
  X(air_thrust_n, 0.0f, 0.0f, 100.0f, "in-flight thrust model: thrust at thr_climb extrapolated to 0 m/s (0 = static_thrust_n)") \
  X(air_prop_speed_mps, 0.0f, 0.0f, 150.0f, "in-flight thrust model: speed where that line reaches 0 (0 = prop_speed_mps)") \
  X(wing_span_m, 2.0f, 0.2f, 10.0f, "wing span (induced drag in the airspeed model)") \
  X(anchor_up_m, 1.0f, -20.0f, 50.0f, "ground dongle antenna height above the take-off ground (its position is found every flight)") \
  X(rssi_p0_dbm, -40.0f, -80.0f, 0.0f, "dongle signal strength at 1 m (RSSI range model)") \
  X(rssi_exp, 2.2f, 1.5f, 4.0f, "RSSI path-loss exponent (2 = free space)") \
  X(ftm_mode, 1.0f, 0.0f, 2.0f, "FTM ranging: 0 off, 1 adaptive, 2 fixed (ftm_frames, ftm_period_ms)") \
  X(ftm_frames, 32.0f, 16.0f, 64.0f, "FTM frames per session when fixed (16, 24, 32 or 64)") \
  X(ftm_period_ms, 200.0f, 200.0f, 2000.0f, "FTM time between bursts when fixed, ms (steps of 100)") \
  X(ftm_airtime_pct, 3.0f, 0.5f, 15.0f, "FTM airtime budget on a good link, % of the radio's time") \
  X(ftm_acquire_s, 120.0f, 0.0f, 600.0f, "FTM at its fastest while the dongle's bearing is not resolved, at most this long after take-off (0 = never)") \
  X(ftm_acq_period_ms, 300.0f, 200.0f, 1000.0f, "FTM burst period while finding the dongle (from the take-off roll), ms (steps of 100)") \
  X(ftm_reach_m, 150.0f, 40.0f, 1000.0f, "FTM ranging reach (slant), m: autonomous flight turns back at 80 %; shortened in flight when sessions fail closer") \
  X(search_rmin_m, 30.0f, 10.0f, 200.0f, "dongle search, range band: turn away below this range, m") \
  X(search_rmax_frac, 0.6f, 0.3f, 0.8f, "dongle search, range band: turn back above this fraction of the FTM reach") \
  X(dl_fit, 2.0f, 0.0f, 2.0f, "FTM ring fit (where the rings cross): 0 off, 1 computed and shown, 2 also locks the dongle early when the geometry is good (VIO only)") \
  X(dl_fit_sd_m, 5.0f, 1.0f, 30.0f, "ring fit lock: largest error (1 sigma), m, or dl_fit_frac of the range if more") \
  X(dl_fit_frac, 0.05f, 0.0f, 0.3f, "ring fit lock: largest error as a fraction of the range") \
  X(dl_fit_mirror, 25.0f, 1.0f, 999.0f, "ring fit lock: chi-square the mirror image must add (999 = only when both fits meet)") \
  X(rssi_bank, 0.0f, 0.0f, 2.0f, "Experiment (A/B test): signal strength in the dongle search. 0 = a capped nudge every 2 s, 1 = every range (capped), 2 = every range, full weight") \
  X(nav_exp, 0.0f, 0.0f, 7.0f, "Experiment (A/B test), add: 1 = distrust the airspeed model while manoeuvring, 2 = floors on VIO scale (3 %) and heading offset (2 deg), 4 = ranges correct the VIO scale once located") \
  X(radio_bw, 0.0f, 0.0f, 2.0f, "dongle link channel width: 0 = 20 MHz only, 1 = 40 MHz when the link is strong and FTM is no worse, 2 = 40 MHz whenever the link allows") \
  X(ftm_off20_m, 0.0f, -10.0f, 10.0f, "FTM range offset at 20 MHz (bench calibration: subtracted)") \
  X(ftm_off40_m, 0.0f, -10.0f, 10.0f, "FTM range offset at 40 MHz (bench calibration: subtracted)") \
  X(ftm_sd20_m, 1.5f, 0.3f, 10.0f, "FTM range error floor at 20 MHz (reflections, calibration), m") \
  X(ftm_sd40_m, 1.5f, 0.3f, 10.0f, "FTM range error floor at 40 MHz, m (1.5 until the bench shows better)") \
  X(link_wait_s, 30.0f, 0.0f, 120.0f, "link lost while hand-flown: climb, head home and wait this long before the failsafe landing (0 = land at once)") \
  X(link_alt_m, 15.0f, 3.0f, 60.0f, "height to climb to while waiting for the link") \
  X(link_home_r_m, 25.0f, 5.0f, 200.0f, "while waiting for the link: fly back until this close to the take-off point (or the dongle, once located)") \
  X(nofly_margin_m, 8.0f, 0.0f, 50.0f, "distance kept from the no-fly areas, m") \
  X(fence_r_m, 0.0f, 0.0f, 5000.0f, "geofence: furthest from the take-off point (navigation estimate), m; 0 = off") \
  X(fence_range_m, 0.0f, 0.0f, 5000.0f, "geofence: furthest radio range from the ground dongle (FTM, or 'at least' when weak), m; 0 = off")

namespace fc {

struct Params {
#define FC_X_FIELD(name, def, lo, hi, desc) float name;
  FC_PARAM_LIST(FC_X_FIELD)
#undef FC_X_FIELD
};

void loadDefaultParams(Params& p);

// Returns 0 when every parameter is inside its range and the relational
// checks pass (e.g. crit < warn voltage); otherwise a non-zero code.
int validateParams(const Params& p);

#ifndef FC_PARAM_TABLE
#if defined(__AVR__)
#define FC_PARAM_TABLE 0  // the name table would not fit in 2 KB of RAM
#else
#define FC_PARAM_TABLE 1
#endif
#endif

#if FC_PARAM_TABLE
int paramCount();
const char* paramName(int index);
const char* paramDescription(int index);
bool paramSet(Params& p, const char* name, float value);
bool paramGet(const Params& p, const char* name, float* value);
#endif

}  // namespace fc

#endif  // FC_PARAMS_H
