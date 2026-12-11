# Hardware selection

Choices for a small (~1 m span, ~0.8–1 kg) 3D‑printed electric plane with
tricycle gear, flying short autonomous test missions at 5–30 m altitude
without GPS. The firmware's sensor drivers sit behind a small HAL
(`firmware/AircraftControl/src/hal/`), so you can swap any part later and
only rewrite its driver.

## Recommended parts

| Role | Part | Why |
|---|---|---|
| Flight computer | **Arduino Nano ESP32** (ESP32‑S3) | Official Arduino board in the Nano footprint and pin labels, 240 MHz dual core with an FPU, 16 MB of flash for on‑board flight logs, 3.3 V logic that matches all the sensors below. |
| Smallest alternative | Seeed **XIAO ESP32‑S3** | 21 × 17.8 mm. It has only 11 pins, so the IMU runs on I2C and the mission is picked from the console. |
| IMU (gyro + accel) | **TDK ICM‑42688‑P** on SPI | See the comparison below. |
| Barometer | **Bosch BMP581** (Adafruit or SparkFun breakout) | Very low noise. Adafruit quotes ±0.4 Pa relative accuracy, about ±3 cm of altitude. |
| Downward rangefinder (optional) | **Benewake TF‑Luna** lidar, I2C mode | 0.2–8 m. Used for a precise flare and touchdown. Much better outdoors than VL53L1X or ultrasonic sensors. |
| Airspeed (optional) | **MS4525DO** pitot module | The standard ArduPilot/PX4/INAV part. Improves speed control in wind. |
| RC receiver (strongly recommended) | Any receiver with **PPM** output | Lets you take over manually at any moment. |
| Power | ESC with a 5 V BEC (≥ 3 A for 4 servos) | The servos run from the BEC. Sensors take 3.3 V from the Nano ESP32. |

Not used in v1: a magnetometer (motor, ESC and battery currents inside a
small fuselage make it unreliable) and GPS. **GPS (e.g. a u‑blox M10) is the
most valuable next addition.** Without it, wind drifts the plane and it lands
some distance from where it took off; the simulator shows how far.

## IMU: why the ICM‑42688‑P

A flight controller needs the raw rotation rate, fast, with little noise and
little delay. It also needs full control of the filtering. Chips that fuse
the data internally (BNO055/BNO085/BNO086) are tuned for phones and VR
headsets. They report orientation, not the low‑latency rates a control loop
wants, and their accuracy depends on a magnetometer that won't behave
inside this fuselage. So the recommendation is a **raw 6‑axis IMU**, with the
fusion done by the firmware's own filter, which the simulator has already
tested.

| Candidate | Verdict |
|---|---|
| **ICM‑42688‑P** ✅ | Lowest gyro noise of your list (2.8 mdps/√Hz) and the de‑facto standard in FPV and wing flight controllers. On‑chip anti‑alias and low‑pass filters, SPI at 24 MHz, 1 kHz+ output. The driver is in `hal/imu_icm42688.cpp`. Caveat: availability. Some breakout makers have reported supply shortages and price spikes. |
| ICM‑45686 (not on your list) | TDK's newer part. ±4000 dps / ±32 g, "BalancedGyro" vibration rejection, better temperature and solder stability. Pixhawk 6X Pro uses it as one of its IMUs. **Best alternative if the 42688‑P is hard to get.** Fewer hobby breakouts so far, and it needs a small new driver. |
| BMI088 (not on your list) | Bosch's drone IMU: vibration robust, ±24 g, used in many Pixhawk‑class autopilots. Noisier than the TDK parts. Prefer SPI; there are known jitter problems with its I2C driver in PX4. |
| LSM6DSV16X (not on your list) | ST part with built‑in low‑power sensor fusion. Users report noticeable drift from that fusion output, so it would be run raw here, where it brings no gain over the 42688‑P. |
| BNO085 / BNO086 | Easiest to start with, since it outputs quaternions directly. The BNO086 is a drop‑in successor to the BNO085. Fine for attitude display, but the fused output, its latency and the magnetometer dependence make it a poorer fit for closed‑loop control. |
| LSM6DSOX | Good low‑power IMU, but its machine‑learning core is no use here and it is noisier than the 42688‑P. |
| MPU‑6050 | End‑of‑life and noisier. Avoid. |
| BNO055 | 100 Hz fusion and I2C clock‑stretching problems (ESP32 is sensitive to them). Avoid. |

Mounting matters more than the chip. Mount the IMU near the centre of
gravity on a little foam or silicone so motor vibration doesn't reach it,
keep it away from the ESC, and route servo wires away from the SPI lines.

## Altitude sensing

* **Barometer (BMP581)** is the main altitude source. Shield it from light
  (a bit of open‑cell foam over it) and from the propeller's air blast.
  Pressure errors at speed are normal. The simulator models a small one.
* **Rangefinder (TF‑Luna)** is only used close to the ground: take‑off
  detection, flare height and touchdown. It is optional; without it the
  barometer is used, and the simulator confirms the landings still work.
  * VL53L1X: ST and ArduPilot both say it is unreliable in bright sunlight.
  * HC‑SR04 ultrasonic: picks up propeller noise, runs at 5 V, has a wide
    cone and is slow. Avoid.
  * TF‑Luna cannot see closer than 0.2 m. The firmware treats a reading that
    drops below that minimum near the ground as "on the ground". Set
    `range_mount_m` to the sensor's height above the runway with the
    aircraft level on its wheels.
  * Mounting: the sensor sits in a ventral access hatch at the lowest point
    of the pod, looking straight down through the hatch, with the parts
    floor above it. The firmware turns the slant reading into a vertical
    height with the attitude (roll and pitch; yaw changes nothing) and then
    corrects for where the sensor is: `range_dx_m` is how far it is ahead of
    the main wheels (0.14 m in the gear workbench layout) and
    `main_half_track_m` is half the main-wheel track (0.095 m), so the agl it
    reports is the height of the lowest main wheel. Nose up 8° in the flare,
    a sensor 0.14 m ahead of the wheels reads about 2 cm more than the wheel
    height; without this the touchdown would be called late.
  * The VL53L1X has a wide cone (about 27°). Over flat ground a tilted
    reading can come from the near edge of the cone rather than straight
    along the axis, so check on the bench: hold it 0.5 m above the floor at
    0°, 10° and 20° of tilt and compare `agl` with a tape measure.

## Airspeed (optional)

Without a pitot tube the firmware flies fixed throttle settings and assumes
cruise speed for its turn maths. That works in light wind; the regression
suite checks it. With an MS4525DO fitted, throttle holds airspeed and the
attitude filter's turn compensation becomes exact. Note that many MS4525DO
modules are specified for a **4.5–5.5 V supply**: power the module from 5 V
and make sure its I2C lines are pulled up to 3.3 V (or use a level shifter)
when it is connected to an ESP32.

## Sources

* TDK InvenSense ICM‑42688‑P product page and SmartMotion flyer (noise figures).
* TDK ICM‑45686 product page and datasheet highlights.
* Bosch BMI088 product page; FCBase notes on the PX4 I2C driver issue.
* ST community threads on LSM6DSV16X SFLP drift.
* CEVA / Mouser BNO085/BNO086 notes; SparkFun BNO086 breakout page.
* Adafruit BMP580/581/585 guide; Bosch BMP581 announcement.
* ArduPilot VL53L0X/VL53L1X page; ST community threads on VL53L1X in sunlight.
* Holybro / RMRC MS4525DO module specifications; PX4 airspeed sensor docs.
* Seeed XIAO ESP32‑S3 wiki (dimensions).

## Is one ESP32 enough?

Yes, for flying, telemetry (including Wi-Fi) and a future GPS. Not for
vision. Rough budget on an ESP32-S3 (240 MHz, dual core, hardware
floating point), per 5 ms control cycle at 200 Hz:

| Work | Time | Notes |
|---|---|---|
| Flight core (estimators, state machine, PIDs, calibration) | ~5–20 µs | 0.1 µs on a PC; tens of times slower on the ESP32 |
| IMU read over SPI | ~30–60 µs | every cycle |
| Barometer / rangefinder / pitot over I2C | ~100–300 µs | staggered, one sensor per cycle |
| Telemetry frame + UDP/serial write | ~50–300 µs | at most one frame per cycle |
| **Total** | **~0.3–0.7 ms of 5 ms (~5–15 %)** | |

The Wi-Fi stack runs on the other core. The firmware measures its own load:
`SYS.cpu_pct`, shown in Developer → Health, with a caution above 80 %. Check
it on the real board. A GPS (NMEA or UBX parsing) adds little; a full EKF
would still fit.

What does need extra hardware:

* **Camera**: always a separate camera board (ESP32-CAM / XIAO ESP32-S3
  Sense). The camera interface and JPEG encoding would disturb the 200 Hz
  control timing, and a camera crash must never affect flying.
* **Vision**: on the ground station (laptop/phone, through the video stream)
  or on an onboard computer (Pi Zero 2 W / Pi 5). See
  [ground-station.md](ground-station.md#obstacle-avoidance-later).
