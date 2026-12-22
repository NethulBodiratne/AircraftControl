# Hardware selection

The v1 aircraft: a 3D-printed 2 m glider-style plane (XFLR5's default plane
until the real model arrives), motor in the nose, a tail-wheel layout with
folding main legs, flying short autonomous test missions at 5–30 m without
GPS or an RC receiver. The full build plan (parts list with prices, layout,
power budget, wiring diagrams) is the claude.ai document "AircraftControl –
wiring, layout and power budget"; this page explains the sensor choices and
how the firmware uses them. The drivers sit behind a small HAL
(`firmware/AircraftControl/src/hal/`), so any part can be swapped by
rewriting only its driver.

## Parts the firmware expects (v1)

| Role | Part | Bus / address | Notes |
|---|---|---|---|
| Flight computer | **ESP32-S3-DevKitC-1 N16R8** (ESP32-S3-WROOM-1, PCB antenna) | — | Needs 5 V on its 5V pin from a **5 V BEC** off the pack. Builds the v1 profile by default (`DEVKITC1_V1`, see [wiring.md](wiring.md)). The Arduino Nano ESP32 is still supported (`NANO_ESP32_V1`, runs off the 3S pack directly); pins below are DevKitC-1 GPIO (Nano pin in brackets). |
| Main IMU | **ICM-42688-P** | SPI, CS GPIO10 (D10) | See the comparison below. |
| Backup IMU + backup compass | **ICM-20948** | I2C 0x69 (its AK09916 at 0x0C) | A different chip from the main IMU, on a different bus. |
| Static barometer | **BMP280** | I2C **0x77** (SDO to 3.3 V) | A BMP581 at 0x47/0x46 is still supported and is found first if fitted. |
| Pitot barometer (optional, not budgeted for now: without it the airspeed comes from a thrust–drag model plus VIO and radio ranges, [radio-link.md](radio-link.md)) | **BMP280** on the pitot tube | I2C **0x76** | Airspeed = pitot − static (`as_src 1`, set automatically when no MS4525DO is found). Each BMP280 stays on its own address. |
| Downward rangefinder | **VL53L1X** (short mode) | I2C 0x29 | 4 cm to about 1.3 m in sunlight, 4 m in the dark. A TF-Luna (0x10, 0.2–8 m) is also supported. |
| Boom compass | **QMC5883L or QMC5883P** | **second I2C bus** (SDA GPIO15 / SCL GPIO16; A6 / A7), 0x0D or 0x2C | Boards sold as "GY-271 QMC5883L" often carry the QMC5883P; the driver reads either. |
| Current and voltage | **INA226** with an R002 (2 mΩ) shunt | I2C 0x40 | The only battery source when fitted (no analog fallback). |
| ESC | BLHeli_S 20 A, set to Bidirectional for reverse thrust | PWM GPIO14 (D4) | `esc_3d 1` with a bidirectional ESC only. |
| Servos | 5 × EMAX ES9051 (4 surfaces + gear) | PWM | Gear servo on GPIO21 (D1), its potentiometer wiper on GPIO1 (A3). |
| Camera and vision computer | Raspberry Pi Zero 2 W + Camera Module 3 Wide (in the canopy, looking forward through the propeller) | UART GPIO17/18 (A0/D0) (VIO link) + Wi-Fi | Powered through a switch on GPIO42 (D2). Records the flight and runs VIO ([vio.md](vio.md)). |

Not fitted: an RC receiver and GPS. The ground station's Wi-Fi manual
control replaces the receiver. Without GPS the autopilot cannot tell where
it is, so autonomous circuits land wherever their timings and the wind put
them (see "Navigation" in [takeoff-landing.md](takeoff-landing.md)). **A
u-blox M10 GPS module is the most valuable next addition** if autonomous
landings on a strip are wanted.

## IMU: why the ICM-42688-P

A flight controller needs the raw rotation rate, fast, with little noise and
little delay. It also needs full control of the filtering. Chips that fuse
the data internally (BNO055/BNO085/BNO086) are tuned for phones and VR
headsets: they report orientation, not the low-latency rates a control loop
wants. So the recommendation is a **raw 6-axis IMU**, with the fusion done by
the firmware's own filter, which the simulator tests.

| Candidate | Verdict |
|---|---|
| **ICM-42688-P** ✅ | Low gyro noise (2.8 mdps/√Hz) and the de-facto standard in FPV and wing flight controllers. On-chip anti-alias and low-pass filters, SPI at 24 MHz, 1 kHz output. Driver: `hal/imu_icm42688.cpp`. |
| ICM-45686 | TDK's newer part, ±4000 dps / ±32 g, better vibration rejection. Best alternative if the 42688-P is hard to get; needs a small new driver. |
| BMI088 | Bosch's drone IMU, vibration-robust, noisier than the TDK parts. Prefer SPI. |
| LSM6DSV16X | Would be run raw here, where it brings no gain over the 42688-P. |
| BNO085 / BNO086 | Fused output, its latency and its magnetometer dependence make it a poor fit for closed-loop control. |
| MPU-6050, BNO055 | Avoid (end-of-life and noisy; 100 Hz fusion and I2C clock stretching). |

Mount both IMUs side by side on the flight-controller shelf near the CG, on
foam tape, axes parallel, so their readings can be compared directly.

## Altitude and airspeed

* **Static barometer (BMP280, 0x77)** is the main altitude source. Its port
  must see static pressure, not cabin pressure: the pod has a cooling inlet
  in the nose and no defined outlet, so cabin pressure rises with speed.
  Fit two small static holes on the pod sides, tube them to a printed cap
  sealed over the sensor, and keep it out of the light. The driver reports a
  sample only when the conversion has changed (the BMP280 has no data-ready
  flag); raw values frozen for 300 ms mark it failed and it is set up again
  (a brown-out leaves it in sleep mode with the last result frozen).
* **Pitot barometer (BMP280, 0x76)**: total pressure from the pitot tube.
  Airspeed = pitot − static − `as_zero_pa`. Two separate sensors drift apart
  with temperature (the datasheet's offset coefficient is about ±1.5 Pa/K),
  and at the stall the dynamic pressure is only about 25–35 Pa, so treat
  airspeed below about 8 m/s as approximate. The zero is taken at
  calibration and again during the last 1.5 s of the countdown, if the readings
  are steady and within 15 Pa of the last zero (a gust on the pitot is not
  taken as zero).
* **Rangefinder (VL53L1X)**: only used near the ground (lift-off detection,
  flare and touchdown). In sunlight it reads to about 1.3 m; the flare starts
  at about 0.9 m. The driver reports a reading only when the sensor's
  data-ready flag is set and marks the sensor failed when no new reading has
  come for about three measurement periods (75 ms at 40 Hz). The flight core
  also ignores it when it disagrees with the barometer by more than 3 m.
  Mounting: in the ventral hatch at the lowest point of the pod, looking
  straight down through a hole (no window), protective film removed. The
  firmware turns the slant reading into the height of the lowest main wheel
  using the attitude and `range_dx_m` (0.14 m ahead of the main wheels),
  `main_half_track_m` (0.095 m) and `range_mount_m` (0.10 m, the sensor's
  height above the ground standing level on the wheels). Check on the bench:
  hold it 0.5 m above the floor at 0°, 10° and 20° of tilt and compare `agl`
  with a tape measure.
* A **MS4525DO** differential pressure sensor is still supported for
  airspeed (`as_src 0`); most modules need a 4.5–5.5 V supply with their I2C
  lines held at 3.3 V.

## Compasses

Two compasses in different places, with the gyro as referee: the boom
compass (QMC5883L or QMC5883P) inside the tail boom, away from the battery
and motor currents, on its own I2C bus; and the ICM-20948's compass at the
CG as the backup. Calibration, current compensation and the cross-checks are
in [redundancy.md](redundancy.md).

## Is one ESP32 enough?

Yes, for flying, telemetry (including Wi-Fi) and a future GPS. Not for
vision. Rough budget on an ESP32-S3 (240 MHz, dual core, hardware floating
point), per 5 ms control cycle at 200 Hz:

| Work | Time | Notes |
|---|---|---|
| Flight core (estimators, state machine, PIDs, calibration) | ~50–150 µs | about 7,400 instructions a step, counted on a PC |
| IMU read over SPI | ~30–60 µs | every cycle |
| Barometers, rangefinder, compasses, INA226 over I2C | ~100–300 µs | staggered |
| Telemetry frame + UDP write | ~50–300 µs | at most one frame per cycle |
| **Total** | **~0.3–0.7 ms of 5 ms (~5–15 %)** | |

The Wi-Fi stack runs on the other core. The firmware measures its own load
(`SYS.cpu_pct`, Developer → Health). A task watchdog resets the board if a
cycle hangs for 1 s, and a reset in the air restarts straight into a
motor-off glide-down ([redundancy.md](redundancy.md)).

Vision runs off the flight controller: the camera and VIO run on the Pi
Zero 2 W, which sends velocity and position estimates over a UART
([vio.md](vio.md)). The flight controller checks every estimate and drops
the Pi if it goes quiet, so a camera or Pi crash only takes away the
position estimate; the plane keeps flying on its own sensors.

## The radio antenna on the plane

The DevKitC-1's ESP32-S3-WROOM-1 module has its antenna printed at the
module's end, overhanging the board edge (the Nano ESP32's NORA-W106 is
built the same way), so the board's placement is the antenna's placement:

* **Line it up with the dongle's antenna.** Both small PCB antennas are
  linearly polarised along their main trace. Mount the dongle upright and
  the plane's board so that trace stands vertical too in level flight: then
  the pattern is round in azimuth (the dongle can be in any direction) and
  the weak spots point up and down, which only matters passing overhead.
  Crossed polarisations cost 10–20 dB, more than the whole margin between
  WEAK and SLIM.
* **Keep the antenna end clear of conductors.** The LiPo, the motor and ESC
  wiring and any carbon rod shadow 2.4 GHz behind them. Put the antenna end
  where the fewest of them sit between it and the ground below and to the
  sides (high in the fuselage, away from the battery bay), with at least
  1–2 cm clear of wires and the ground plane of other boards.
* **Measure, don't guess.** On the ground, 20–30 m from the dongle, turn the
  plane through 360° in steps of 30° (and bank it ±30°): the FtmBench `tlm`
  lines and the ground station's signal meter show the pattern. A null of
  more than ~10 dB in one direction means move or turn the board.

## Sources

* TDK InvenSense ICM-42688-P and ICM-45686 product pages; Bosch BMI088.
* Bosch BMP280 datasheet (noise, offset temperature coefficient).
* ST VL53L1X datasheet and Ultra Lite Driver; ESPHome VL53L1X notes.
* QST QMC5883L and QMC5883P datasheets; Adafruit QMC5883P guide.
* TI INA226 datasheet (Mask/Enable register, conversion ready flag).
* Holybro / RMRC MS4525DO module specifications.
