# Redundant sensors

The v1 plane has no GPS and no RC receiver, so when a sensor fails, nobody can
take over. Instead the plane carries spares, compares them all the time, and
keeps flying on the healthy one. When nothing is left to fly on, it glides
down with the motor off.

| Sensor | Main | Backup | Different type? |
|---|---|---|---|
| IMU (gyro + accelerometer) | ICM‑42688‑P on SPI, FC shelf | ICM‑20948 on I2C, same shelf, axes parallel | yes: different chip, bus and maker family |
| Compass | QMC5883L or QMC5883P inside the tail boom, on its own I2C bus | the ICM‑20948's built‑in AK09916 | yes |
| Static pressure (altitude) | BMP280 at 0x77 on a static port | BMP280 on the pitot tube, minus the dynamic pressure | same chip, separate sensor |
| Airspeed | BMP280 (pitot) − BMP280 (static) | none: flies on pitch and throttle | — |
| Static pressure, both barometers lost | — | VIO height from the Pi (`vio_use_alt 1`), held by the IMU | yes: camera |
| Height near the ground | VL53L1X, cross-checked against the barometer | barometer + touchdown detection | yes |
| Thrust | motor + ESC | none: current check → abort on the ground, glide down in the air | — |
| Flight computer | ESP32-S3-DevKitC-1 | none: task watchdog → restart → motor-off glide-down | — |

All of the code lives in `core/sensor_manager.{h,cpp}`, between the raw sensor
frame and the flight controller. It is the same code on the board, in the
native simulator and in the browser simulator. It is left out on the Arduino
Nano (2 KB of RAM).

## How each failure is handled

**IMU.** Each IMU is checked every sample: data arriving (100 ms timeout),
finite numbers, physically possible values (< 2000 °/s, < 16 g), and a
"frozen bus" check (40 identical gyro samples in a row while the other IMU
is clearly alive). A hard fault switches to the other IMU at once. While both
work, the backup's small offset from the main one is learned (5 s time
constant), so the switch causes no jump. In flight the switch is **latched**:
the plane does not flip back to a main IMU that came back. The camera navigation
is told and starts again on the backup's readings at once, at the speed it was
flying ([vio.md](vio.md), "Starting, and starting again in the air"). Without a backup,
an IMU failure still ends in the motor-off glide (`GLIDEFS`).

If both IMUs keep working but **disagree** (gyro difference > 14 °/s for
0.75 s, or accelerometer > 4 m/s²), there is no way to tell which is wrong.
The main IMU stays in use, the `DISAGREE` fault and an event are raised, and
the plane will not arm until they agree again. (Three IMUs could vote; for a
plane that flies for 10 minutes the extra cost and wiring are not worth it.)

**Barometer.** If the static BMP280 fails, the pitot BMP280 stands in for it:
total pressure minus the last known dynamic pressure. Altitude keeps working,
the plane does not go into the emergency landing it would otherwise do, and
`BARO_BACKUP` is set. Airspeed is lost at that moment (it needs both), so the
controller flies on pitch, like a plane without a pitot.

With VIO running (`docs/vio.md`) the barometers have a third backup: the
height VIO measures from the camera and the IMU. It is used (a) when the
pitot barometer stands in for the static one but there is no airspeed to
subtract (it then reads several metres low), and (b) when both barometers
are gone: the plane keeps flying the mission on VIO height instead of going
into the emergency landing. With `vio_enable 2` the plane may even take off
with no barometer at all, but only once VIO reports a height on the roll;
otherwise the take-off is aborted at 95 % of VR (`EV_TO_NO_HEIGHT`).

**Compass.** Both compasses are corrected for hard iron (offset), soft iron
(per-axis scale) and battery current (gauss per ampere), then:

* field strength must be 0.8–1.2 × the calibrated Earth field — a magnet, a
  current loop or a bad calibration fails this; a rejected compass must read
  correctly for 3 s before it is trusted again;
* the two tilt-compensated headings must agree within 20° (3 s).

The boom compass is preferred; if it is rejected, the backup takes over. If
they disagree and both pass the strength check, **neither** is used and the
gyro carries the heading — on a short flight that drifts only a few degrees,
while a wrong compass would steer the plane off. The heading is pulled
toward the compass slowly in flight (`mag_gain`, 10 s time constant) and
quickly on the ground.

*Why not three compasses?* With a third (for example a 9‑axis main IMU), the
two inside the fuselage would sit in the same motor and battery field and
could out-vote the clean boom compass in exactly the failure that matters.
Two different compasses in two different places, plus the gyro as referee,
is the better arrangement.

**Rangefinder.** Two checks. The driver reports a reading only when the
VL53L1X's data-ready flag is set, and marks the sensor failed when no new
reading has come for about three measurement periods (a sensor that reset
goes back to standby and still answers on I2C, so without this it would
report its last height for ever). The flight core then compares it with the
barometric height whenever that is live (armed, off the parking spot): more
than 3 m apart and the rangefinder is ignored (event, `RANGE` fault) until
they agree within 2 m for 1 s. That also catches a reading through a dirty
hole or off a bush. Without a rangefinder the flare runs on the barometer
(see [takeoff-landing.md](takeoff-landing.md)).

**Motor.** If the throttle is above 50 % (or above 33 % while the plane flies
slowly enough for the propeller to pull) for 2 s and the pack current stays
below `motor_fail_a` (1 A), the motor or ESC has failed: `MOTOR` fault,
event, and the glide-down landing (needs the current sensor). On the
take-off roll the same check aborts and brakes at any speed.

**Battery.** The warning (`batt_warn_v`) and critical (`batt_crit_v`)
levels are compared with the voltage the pack would have at rest: measured
voltage + current × `batt_r_ohm` (0.05 Ω: pack, connectors, fuse and shunt).
Without that, the 0.5–1 V sag of a 14 A climb late in a flight read as an
empty pack. Telemetry's `batt_v` is that compensated value.

**Stale data.** Every I2C driver reports a sample only when it is new: the
VL53L1X and QMC5883L/P by their data-ready flags, the INA226 by its
conversion-ready flag (CVRF), the BMP280 (which has no such flag) by its raw
conversion changing. A sensor that stops producing new data is marked
failed (VL53L1X after ~3 periods, the others after 300 ms), so the timeouts
above see it. A BMP280 that froze is set up again twice a second.

**I2C buses.** On the v1 board the boom compass has the second I2C bus to
itself, so a fault in its long lead cannot take the other sensors down.
Each bus counts failed transfers; after 8 in a row it is freed (SCL clocked
until a stuck device lets go of SDA, a STOP, the controller restarted), at
most every 250 ms, and also at power-up. Sensors that stopped answering are
restarted every 5 s on the ground; not in flight, where some take a few
hundred milliseconds to start.

**Flight computer.** A task watchdog resets the board if a control cycle
hangs for 1 s (otherwise the LEDC timers would keep sending the last pulses:
frozen surfaces, the motor at its last throttle). Once a second in flight
the board saves its gyro bias, ground pressure and runway heading in RTC
memory, which survives a watchdog, crash or brown-out reset. If it restarts
with that record present, it skips the ground calibration, arms in the air
and glides down with the motor off (event "FLIGHT COMPUTER RESTARTED IN THE
AIR"). A power-up from cold never does this. The ESC pin stays silent until
the parameters are loaded, so a restart never sends it a wrong "off".

**Before take-off.** Arming is refused when the plane is on a backup, a
fitted backup has failed, sensors disagree, or a compass procedure is
running.

## Power: everything stays on

The backups draw very little, and they are only useful if they are warm and
already agree when the main sensor fails:

| Part | Current | In power-saving mode |
|---|---|---|
| ICM‑20948 (accel + gyro + compass) | ~3 mA | read at 10 Hz instead of 100 Hz |
| QMC5883L | under 1 mA at 100 Hz | read at 10 Hz |
| BMP280 | ~0.7 mA at 26 Hz | read at 10 Hz |

About 5 mA in total (~25 mW), under 0.1 % of the cruise current.

## Ground procedures

**Compass calibration** (`magcal start`, or *Developer → Redundancy &
compass → Calibrate compass*). Away from cars and steel, turn the plane
slowly through every direction for 15–20 s: nose up, nose down, each wingtip
down, upside down. A least-squares ellipsoid fit gives the offsets and
scales of both compasses and the field strength (`mag_field`). It finishes
by itself when all eight direction sectors are covered (`magcal stop`
finishes early). Redo it after moving anything magnetic near a compass.

**Compass motor test** (`magmot start`, *Motor test*). Needs the current
sensor. **The propeller spins** (0 → 60 % over 8 s, while disarmed): hold the
plane firmly. The interference per ampere of both compasses is fitted by
least squares into `mag1_c*` / `mag2_c*`. Movement (> 35 °/s) stops the test.

**Airspeed zero** (`aszero`, *Zero airspeed*). With `as_src = 1` the two
barometers never read exactly the same; the difference at zero airspeed is
stored in `as_zero_pa`. It also runs at every ground calibration (cover the
pitot tip, no wind) and during each arming warning, where the new zero is
kept only if the readings were steady (spread under 2 Pa) and within 15 Pa
of the old one; otherwise event "airspeed re-zero at arming skipped".

## Parameters

| Name | Default | Meaning |
|---|---|---|
| `as_src` | 0 (set to 1 automatically at boot when a BMP280 is found and no MS4525) | airspeed source |
| `as_zero_pa` | 0 | pitot − static barometer at zero airspeed |
| `motor_fail_a` | 1.0 | current below which high throttle (or 0.33 and more, slow enough for the propeller to pull) means a failed motor (0 = off) |
| `batt_r_ohm` | 0.05 | pack + wiring resistance for the sag-compensated battery voltage |
| `mag_use` | 1 | use the compass once calibrated |
| `mag_field` | 0 | calibrated field strength (0 = not calibrated: compass not used) |
| `mag_decl_deg` | 0 | magnetic declination |
| `mag_gain` | 0.1 | heading correction rate in flight, 1/s |
| `mag1_o*`, `mag1_s*`, `mag1_c*` | 0, 1, 0 | boom compass offset, scale, current coefficient (x, y, z) |
| `mag2_o*`, `mag2_s*`, `mag2_c*` | 0, 1, 0 | backup compass |

## Telemetry and screens

`RED` message (1 Hz radio, 2 Hz USB): see
[telemetry-protocol.md](telemetry-protocol.md). Fault bits 13–17:
`IMU_BACKUP`, `BARO_BACKUP`, `MAG`, `MOTOR`, `DISAGREE`. The ground station
shows them on *Developer → Redundancy & compass* (which sensor flies, the
cross-check charts, the calibration buttons), on *Health & faults*, and as
spoken warnings.

## Simulator

The JSBSim simulator (`sim/sil.py`) models the backup IMU, the boom compass
and the pitot barometer (its own offset and a slow drift), and can fail each
one (`--fail imu@T`, `imu2`, `mag`, `pitot`, `rangefreeze`, `rangestuck`,
`motor`, `gearstuck`). The browser simulator models the backup IMU (its own
bias and noise), both compasses (different hard/soft iron, and current interference ~0.3 mG/A in
the boom vs ~2 mG/A at the CG), and the pitot barometer (its own offset and
drift). The Simulator panel can switch each one off and inject: main IMU
frozen, backup IMU, pitot barometer, either compass, a magnet near the boom
compass, plus the existing IMU / barometer / motor failures. During compass
calibration the simulator turns the plane around for you.

The drivers (`hal/imu_icm20948`, `hal/baro_bmp280`, `hal/mag_qmc5883l` with
its QMC5883P support, `hal/power_ina226`, `hal/rangefinder_vl53l1x`,
`hal/bus`) follow the datasheets and compile on every board in CI but have
**not run on hardware yet**: check them with the `sensors` console command
before the first flight.
