# Telemetry protocol

The flight controller, the simulator and the ground station all use the
same text protocol. The encoder and parser are implemented once in C++
(`firmware/AircraftControl/src/link/telemetry.cpp`). The firmware uses it
directly, and the simulator calls the same code through `sim/native/sil_api.cpp`.
The Python side lives in `ground/protocol.py`. `tests/test_protocol.py`
checks that the C++ and Python sides agree byte for byte.

## Frame format

```
$TYPE,field1,field2,...*HH\r\n
```

* `HH` is the XOR of every character between `$` and `*`, as two hex digits
  (the same checksum NMEA/GPS sentences use).
* A line that does not start with `$` is ordinary console text, such as a
  reply to `status` or a boot message. You can still read everything in a
  plain serial monitor.
* Frames are at most 127 characters. Numbers use a decimal point. `nan`
  means "not available".
* Damaged frames (wrong checksum, wrong number of fields, values out of
  range) are dropped on both sides.

## Links

| Link | Baud / port | Notes |
|---|---|---|
| USB cable | 115200 | Bench work. The flight controller starts streaming when the ground station sends its first heartbeat. It stops 5 s after the last one, so the Arduino serial monitor stays readable. |
| Telemetry radio (SiK 433/915 MHz etc.) | 57600 | Set `TELEM_UART 1` in `board_config.h`. Nano ESP32 pins RX0/TX0, ESP32 DevKit RX 39 / TX 15, Mega Serial1. Streams all the time so you can see the plane even if the uplink fails. The XIAO ESP32-S3 has no free pins for this. |
| Wi-Fi (UDP) | GCS listens on 14560, aircraft on 14561 | `TELEM_UART 2`, ESP32 only: no radio to buy. The plane is an access point "AircraftControl" (password `flyplane1`, change with `wifi ap NEWPASSWORD`), or joins a hotspot with `wifi join SSID PASSWORD`. It broadcasts until it hears the ground station, then sends straight to it. Also used by the PC simulator (`sim/sil.py --gcs`). |
| Ground dongle (Wi-Fi + ESP-NOW, USB serial on the laptop) | USB serial (any baud) | `TELEM_UART 2` + `GS_DONGLE 1` (the default on the v1 boards): the plane joins an ESP32-S3 "dongle" plugged into the laptop ([radio-link.md](radio-link.md)). Same UDP frames as above while joined; at the edge of range the plane switches to long-range mode and the slim set, and frames go over ESP-NOW while it re-joins. The ground station opens the dongle's serial port like a USB link. |

Rate profiles (one frame per control cycle at most, so a slow port can never
stall the 200 Hz loop):

| Message | Radio | USB / Wi-Fi | Power saving |
|---|---|---|---|
| SYS | 2 Hz | 4 Hz | 1 Hz |
| ATT | 10 Hz | 25 Hz | 4 Hz |
| ALT | 5 Hz | 10 Hz | 2 Hz |
| OUT | 5 Hz | 10 Hz | 1 Hz |
| IMU | 5 Hz | 25 Hz | 0.5 Hz |
| RC | 2 Hz | 5 Hz | 0.5 Hz |
| SEN, CAL | 1 Hz | 2 Hz | 0.25 Hz |
| SPD | 0.5 Hz | 1 Hz | 0.25 Hz |
| RED | 1 Hz | 2 Hz | 0.25 Hz |
| TKO | 1 Hz | 2 Hz | 0.25 Hz |
| NAV | 2 Hz (2–10 Hz on the dongle link, below) | 10 Hz | 0.5 Hz |
| PI | 1 Hz | 2 Hz | 0.25 Hz |
| LNK | 1 Hz | 2 Hz | 0.5 Hz |
| RDY | 2 Hz | 4 Hz | 0.5 Hz |
| RWY | 1 Hz | 2 Hz | 0.5 Hz (armed only) |
| DLC, DFT | 0.5 Hz | 1 Hz | — (DLC only while the dongle is being found; DFT also after it, while the re-check has a verdict) |

On the dongle's Wi-Fi link NAV is **adaptive**: the plane counts the
airtime of every telemetry line (one Wi-Fi frame each, at the slowest HT
rate, so it errs high: `radio::AirtimeMeter`) and adds FTM's own estimate.
On a GOOD link NAV goes out every 100–500 ms, as often as keeps telemetry
plus FTM within 20 % of the channel; WEAK sets it to 2 Hz, slim and power
saving keep their own rate. In practice telemetry and FTM take about 2.5 %
of the channel, so a good link gets 10 Hz.

A fourth profile, **slim**, is used by the dongle link when its tier is
SLIM or LOST (weak signal or heavy loss, [radio-link.md](radio-link.md)):
only SYS 1 Hz, ATT 4 Hz, ALT 2 Hz, NAV 0.5 Hz, LNK 1 Hz, RDY 1 Hz and RWY 0.5 Hz, about
0.25 kB/s, which fits the long-range rates. The full profile returns when
the link has been good for 3 s.

The radio profile uses about 2 kB/s of the ~5.7 kB/s a 57600-baud radio
carries; power saving about 0.6 kB/s. Console commands: `tlm usb` /
`tlm radio` / `tlm on|off|auto`; `powersave on|off` (parameter `power_save`)
switches to the power-saving profile and also slows the barometer,
rangefinder and airspeed reads to 10 Hz and the battery reads to 5 Hz. The
IMU and the control loop always run at full rate.

## Aircraft → ground station

All `t_ms` fields are milliseconds since the flight controller booted.
Angles are in degrees with the aerospace sign conventions from
[conventions.md](conventions.md).

| Type | Fields |
|---|---|
| `ATT` | t_ms, roll, pitch, yaw, roll_sp, pitch_sp, p_dps, q_dps, r_dps |
| `IMU` | t_ms, ax, ay, az (m/s², specific force, body FRD), gx, gy, gz (rad/s), imu_ok, vib (m/s² rms, vertical). The six readings are means over all control cycles since the last frame, `vib` is what the mean took out: the motor's vibration |
| `ALT` | t_ms, alt, alt_sp, agl (m), vz (m/s, up +), airspeed (m/s, −1 = no sensor), range_m, range_valid |
| `SEN` | t_ms, baro_pa, baro_temp_c, baro_ok, range_ok, diff_pa, airspeed_ok, battery_ok, imu_ok — the readings the controller actually used (after the redundancy layer: e.g. diff_pa from the two barometers when as_src = 1) |
| `OUT` | t_ms, armed, throttle (0..1), ail_l, ail_r, elev, rud (deg), us_ail_l, us_ail_r, us_elev, us_rud, us_esc |
| `SYS` | t_ms, phase, mission (latched), mission_select, armed, airborne, calibrated, faults (hex), batt_v (sag-compensated: measured + current × `batt_r_ohm`), batt_warn_v, batt_crit_v, loop_ms, rc_ok, gcs_manual, cpu_pct (share of each control period spent working; `nan` in simulators), batt_a (A from the current sensor, −1 = none), psave (0 normal, 1 power saving, 2 ground idle) (1 = power saving) |
| `CAL` | t_ms, mask, done (bits: 1 trim, 2 throttle, 4 roll, 8 pitch), p_trim, p_thr, p_roll, p_pitch (progress %), test (0, 1 roll doublet, 2 pitch doublet), trim_roll, trim_pitch, thr_cruise, roll_eff, pitch_eff (rad/s per unit effort), roll_ratio, pitch_ratio (gain scale applied), p_speed (progress %), speed_best (m/s, 0 = not yet / no airspeed) — see [inflight-calibration.md](inflight-calibration.md) |
| `SPD` | t_ms, n (points measured), power_measured (1 = current sensor, 0 = throttle estimate), objective (0 range, 1 endurance), cruise_speed (m/s, the current parameter), v1, p1 … v5, p5 (airspeed m/s, power W or relative) |
| `RED` | t_ms, imu_act (0 none, 1 main, 2 backup), imu1_ok, imu2_ok (2 = not fitted), imu_dis (IMUs disagree), gyro_diff (°/s), baro_src (0 none, 1 static, 2 pitot barometer), baro1_ok, baro2_ok (2 = not fitted), as_src (0 differential sensor, 1 two barometers), mag_act (0 gyro only, 1 boom, 2 backup), mag1_ok, mag2_ok, mag1_n, mag2_n (field strength / calibrated field), mag_hdg (°), hdg_diff (boom − backup, °), mag_dis, magcal (0 idle, 1 running, 2 done, 3 failed), magcal_pct, magmot (0 idle, 1 running, 2 done, 3 stopped), magmot_pct — see [redundancy.md](redundancy.md) |
| `TKO` | t_ms, vs, v1, vr, v2 (m/s), accel0 (predicted m/s² at the start of the roll), d_req (m needed incl. rotation), runway (m), rwy_ok, v_roll (m/s estimated on the roll), dist (m rolled), gear (0 none, 1 fixed, 2 up, 3 moving, 4 down, 5 not confirmed), gear_pos (gear servo position from its potentiometer: 0 up … 100 down, 255 = no feedback, timed), td_vz (m/s at the last touchdown), fbw (fbw_mode), fbw_stab (1 while flying stabilized manual), a_ratio (measured / predicted roll acceleration) — see [takeoff-landing.md](takeoff-landing.md) |
| `RC` | t_ms, rc_ok, ch1..ch6 (µs) |
| `NAV` | t_ms, mode (0 off, 1 VIO, 2 dead reckoning, 3 lost), pn, pe (m north/east of the arming point), vn, ve (m/s ground velocity), wn, we (m/s wind estimate), va (m/s air speed estimate), vio_hdg_off (°, VIO frame to north), vio_scale (VIO distance scale estimate), pos_sd (m, 1σ), vio_h (m, VIO height above take-off), features, vio_st (0 off, 1 init, 2 ok, 3 degraded, 4 lost), vio_age_ms, rejects — see [vio.md](vio.md). Not sent while `vio_enable` is 0 |
| `PI` | t_ms, alive, vio_req (0 off, 1 standby, 2 run, 3 shut down), cpu_pct, temp_c, freq_mhz, lag_ms (frame to VIO result, max over the last second), dropped (frames last second), blade_pct (image masked as propeller blades), recording, throttled (hex, Pi firmware flags: 1 under-voltage now, 2 clock capped, 4 throttled, 8 temperature limit; the high nibble = the same since boot), mode (bits 0–3: 0 light, 1 medium; bit 4 (16): Pi too hot, stepped down to light and 15 fps; bit 5 (32): ready for take-off; bit 6 (64): shutting down; bit 7 (128): cannot run, no camera or calibration). Not sent while `vio_enable` is 0 |
| `RDY` | t_ms, stage (0 none, 1 waiting, 2 countdown), unmet (bits: 1 Pi, 2 rangefinder, 4 gear, 8 ground link, 16 flight log), skipped (1 = override), left_s (until it gives up, or until the motor starts), pi_pwr (0 off, 1 on, 2 shutting down, 3 no power switch), pi_hold_s (a chosen mission still keeps the Pi on this long) — see [takeoff-landing.md](takeoff-landing.md) |
| `RWY` | t_ms, src (landing where: 0 headings and timers, 1 this flight's take-off point, 2 the runway named by the ground station), known, ok (confirmed), wait (circling until it is), stage (0 not landing, 1 to the downwind leg, 2 downwind, 3 turning, 4 final), n, e (landing point, m from this flight's take-off point), hdg (deg), off (m right of the centre line), togo (m to the landing point) — only while armed |
| `FPL` | flight plan, sent when there is one: t_ms, st (1 only part received, 2 ready, 3 flying, 4 over), n, laps, crc, cur, lap (from 1), stage (0 on the way, 1 circling), togo (m), tn, te (the point, m from the take-off point), alt, left (turns or s still to circle), why (1 complete, 2 dongle not found, 3 position, 4 dongle lost, 5 battery or time, 6 pilot, 7 safety action). 1 Hz (USB 2 Hz, slim 0.5 Hz) |
| `NFZ` | no-fly areas, sent when there are any: t_ms, st (1 only part received, 2 ready), n, crc, act (1 watching, 2 turning away, 3 inside one, 4 not watched: no position or dongle), which (the nearest area at this height, from 1; 0 none), near (m to its edge, negative inside). 1 Hz (USB 2 Hz, slim 0.5 Hz) |
| `ECO` | the self-tuned speed, in flight: t_ms, st (0 off, 1 finding out how fast it flies, 2 known but not used in this phase, 3 flying the tuned speed, 4 too slow for this bank: climb power), v and sd (airspeed estimate, m/s), target, floor (slowest safe speed now), best (from the power curve alone), known (1 airspeed from the wing's angle, 2 power curve), a0 (deg), slope (deg per lift coefficient), p0, p1, p2 (W = p0 + p1·v³/1000 + p2·10/v). 1 Hz (USB 2 Hz, power saving 0.25 Hz, not in slim) |
| `GLD` | t_ms, src (what it would glide to: 0 nothing in reach, 1 original runway, 2 take-off point, 3 beside the dongle), active (0 only computing, 1 turning towards it, 2 straight, 3 last turn, 4 final, 5 circling down), have (m of height to give away), need (m the path costs), ld (glide ratio), len (m), n, e (landing point, m from the take-off point), hdg (deg), v (glide speed m/s) — in the air |
| `GLP` | t_ms, count, then north, east of each point of that path |
| `LNK` | t_ms, tier (0 good, 1 weak, 2 slim, 3 lost), rssi (dBm median, 127 = none), loss (% heartbeats lost), lr (1 = long-range mode), ftm_run (1 = a session is running), frames, period_ms (the FTM setting chosen for the current/last session), reason (why: 0 off, 1 no link, 2 command pending, 3 backing off, 4 fixed, 5 position needed, 6 position good, 7 overhead, 8 weak link, 9 power save, 10 poor quality, 11 on the ground, 12 finding the dongle, 13 channel width changing), valid_pct, scatter (m, spread of the last session, `nan` = unknown), range (m, last radio range the navigation used), range_src (0 none, 1 FTM, 2 RSSI, 3 RSSI/link-loss lower bound), range_age_ms, bw (channel width, 20 or 40 MHz), bw_reason (0 20 MHz only, 1 waiting for a strong link, 2 strong link, 3 signal weak, 4 packets lost, 5 link tier / long range, 6 FTM worse at 40 MHz, 7 dongle did not answer, 8 backing off, 9 hand-flown), bw_sw (1 = changing), dl_st (the dongle's position: 0 unknown, 1 measuring the ground ring, 2 finding the bearing, 3 located), dl_n, dl_e (m from the take-off point: the lock, or the leading candidates), dl_sd (m), dl_r0 (ground ring, m), dl_cands, dl_clusters (2 = mirror image not resolved), dl_lead (% of the weight in the leading cluster), dl_rechecks, reach (m, FTM reach now), reach_range (m, the range judged against it, 0 = none), reach_st (bit 0 turning back, bit 1 out of reach, bit 2 the located dongle's position is being checked) — dongle link only, see [radio-link.md](radio-link.md). dl_n, dl_e, dl_sd and dl_r0 are whole metres, so the widest line stays within 128 characters |
| `DFT` | t_ms, ok, n, e (m from the take-off point), major, minor (m, 1-σ error ellipse), ang (major axis from north, deg), mirror (χ² the mirror image adds; 999 = unambiguous), bias (m, common range offset), used (rings), locked (1 = the lock came from the fit), check (after the lock: 1 = the fit agrees with the located dongle, 2 = it disagrees) — where the FTM rings cross while the dongle is being found, and after the lock as a re-check, see [radio-link.md](radio-link.md) |
| `DLC` | t_ms, n, then n × (north m, east m, weight %): the candidate dongle positions while the bearing is unresolved (up to 12, strongest first; n = 0 otherwise). Variable length, 1 Hz (USB) / 0.5 Hz (radio), not in the save or slim profiles |
| `RNG` | t_ms, n, then n × (seq, kind × 10 + status, north m, east m, range m, low m, high m): the newest radio ranges as the navigation saw them, newest first (n ≤ 2, to fit a line). kind 1 FTM, 2 signal strength, 3 at least this far; status 0 used, 1 rejected, 2 not used. North/east is where the plane thought it was when the range was measured (from this flight's take-off point); range, low and high are horizontal, at the dongle's height (low–high the likely spread). seq counts every range, so the ground station drops repeats and sees gaps. 4 Hz (USB) / 2 Hz (radio) / 0.5 Hz (save), not in slim. Sent only once there is a range |
| `EVT` | t_ms, level (0 info, 1 warn, 2 error), text |
| `ACK` | cmd, ok, text (reply to a `CMD`) |

Reserved for hardware that v1 does not have yet. The ground station shows
these as soon as they arrive:

| Type | Fields |
|---|---|
| `GPS` | t_ms, fix, sats, lat, lon, alt_msl, gs (m/s), track (deg) |
| `ESC` | t_ms, rpm, current_a, temp_c, esc_v |
| `OBS` | t_ms, cls, conf (0..1), bearing (deg, right +), elev (deg above the horizon, centre of the object), dist_m (estimated), top (deg above the horizon, top of the object), width (deg, angular width) |
| `CAM` | t_ms, recording, photos, free_mb |

Fault bits (`faults`): 0 IMU, 1 BARO, 2 RANGE, 3 AIRSPEED, 4 BATT_LOW,
5 BATT_CRIT, 6 RC_LOST, 7 UPSET, 8 TAKEOFF_ABORT, 9 FLIGHT_TIME, 10 CONFIG,
11 NOT_LEVEL, 12 LOW_ENERGY (elevator at full nose-up while not climbing:
stall risk; the flight controller rolls wings level and adds power; clears
itself when recovered), 13 IMU_BACKUP, 14 BARO_BACKUP, 15 MAG, 16 MOTOR,
17 DISAGREE ([redundancy.md](redundancy.md)).

## Ground station → aircraft

| Frame | Meaning |
|---|---|
| `$HB,seq*HH` | Heartbeat, 2 Hz. Any valid frame counts as "link alive". |
| `$MAN,enable,roll,pitch,yaw,throttle*HH` | Manual sticks, 20 Hz while flying from the screen. roll/pitch/yaw −1000..1000 (roll right, nose up, nose right are positive), throttle 0..1000. |
| `$CMD,text*HH` | Any console command (`mission 3`, `arm yes`, `disarm`, `calib`, `set roll_kp 1.2`, `avoid climb`, `glide`, `return`, `nofly ...` ([no-fly.md](no-fly.md)), `plan ...` ([flight-plan.md](flight-plan.md); refused while armed), `runway here`, `runway DN DE HDG ok` (where to land with `land_at` 2: m north and east of the dongle, degrees; without `ok` it circles until confirmed), `powersave on`, `save`, …). Answered with `ACK`. The text may start with an id, `#17 arm yes`: the ground station re-sends it until the ACK (which echoes `#17 arm yes`) arrives, and the aircraft executes each of the last 16 ids only once (a repeat is answered with ACK text `repeat`). |

### Manual control safety rules

Manual frames are turned into RC pulse widths (`tlm::manualToRc`) and enter
the flight core through the same path as a real RC receiver. The rules are
implemented once, in `tlm::GcsLink` (`link/telemetry.cpp`), which the
firmware and the browser simulator both use (unit-tested in
`tests/test_main.cpp`). All of the
existing pilot-override logic therefore applies unchanged:

1. **A real RC receiver with signal always has priority.** Ground-station
   sticks are ignored while it is receiving.
2. Nothing is injected until the ground station first asks for manual
   control. A flaky telemetry link can never disturb an autonomous mission.
3. If stick frames stop for **0.5 s** (browser frozen, tab closed, window
   lost focus), the mode switch goes back to AUTO. The autopilot then
   circles and holds altitude (ORBIT).
4. If **all** frames stop for **1 s** while the ground station is flying,
   that counts as "RC lost". The plane climbs, flies home and waits
   `link_wait_s` for the link (phase LNKWAIT), then lands: see
   [ground-station.md](ground-station.md).
5. The browser only sends sticks while the pilot has confirmed control. The
   ground-station program stops forwarding them 0.3 s after the browser goes
   quiet.

Manual flying goes through the fly-by-wire layer: stabilized by default
(`fbw_mode 1`), direct with `fbw_mode 0`. Practise in the simulator first.

Commands that would cut the link or stall the loop are refused while armed
(answered on the console with "refused while armed"): `wifi ap|join`, `tlm
off`, `save`, `erase`, `logs`, `params`, as well as `set`, `dump`, `defaults`,
`mission` and `aszero`.
