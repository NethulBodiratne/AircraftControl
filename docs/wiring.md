# Wiring

All recommended sensors are **3.3 V** parts and the ESP32 boards are
**3.3 V only**. Never connect a 5 V signal to an ESP32 pin.

## Arduino Nano ESP32 (recommended)

| Pin | Connects to | Notes |
|---|---|---|
| D0 | Mission DIP switch bit 2 → GND | (A3 reads the gear servo) |
| D1 | Retractable gear servo (`gear_type 2`) | PWM |
| D2 | RC receiver PPM out, **or** the Pi Zero power switch | `PIN_PI_POWER D2` turns PPM off |
| D3 | Left aileron servo signal | |
| D4 | ESC signal | outputs "motor off" (1000 µs) from power‑up; with `esc_3d 1` the centre (1500 µs) |
| D5 | Right aileron servo signal | |
| D6 | Elevator servo signal | |
| D7 | ARM switch → GND | **latching** toggle; ON = arm request |
| D8 | Status LED (+330 Ω) | patterns in the table below |
| D9 | Rudder servo (+ nose‑wheel steering) | |
| D10 | ICM‑42688‑P CS | SPI |
| D11 / D12 / D13 | ICM‑42688‑P SDI / SDO / SCLK | SPI MOSI / MISO / SCK |
| A0 | Battery divider midpoint | 47 kΩ from battery +, 10 kΩ to GND (not needed with an INA226) |
| A1 / A2 | Mission DIP switches → GND | bit 0 / 1 (bit 2 on D0) |
| A3 | Gear servo position (potentiometer wiper) | through 33 kΩ / 47 kΩ divider; ADC1 |
| A6 | Current sensor (optional) | ≤ 3.3 V (not needed with an INA226) |
| A4 / A5 | I2C SDA / SCL | static barometer (BMP581 0x47, or BMP280 0x77), INA226 0x40, rangefinder (TF‑Luna 0x10 or VL53L1X 0x29), MS4525DO, ICM‑20948 backup IMU, BMP280 pitot barometer 0x76, QMC5883L boom compass |
| 3V3, GND | Sensor power | |
| on‑board RGB (red) | Error LED | |

Mission switches (ON = switch closed to GND; on the AVR Nano bit 2 stays on A3):

| D0 A2 A1 | Mission |
|---|---|
| 0 0 0 | 0 – none (bench mode, will not arm) |
| 0 0 1 | 1 – calibrate (arm switch re‑runs sensor calibration) |
| 0 1 0 | 2 – taxi straight, stop |
| 0 1 1 | 3 – take‑off → circuit → land |
| 1 0 0 | 4 – take‑off → orbit → land |

## Seeed XIAO ESP32‑S3 (smallest)

| Pin | Connects to |
|---|---|
| D0 | Battery divider |
| D1 | ARM switch → GND |
| D2 | RC PPM |
| D3 | Left aileron |
| D4 / D5 | I2C SDA / SCL (**IMU on I2C** at 0x68, plus BMP581, TF‑Luna, MS4525DO) |
| D6 | Right aileron |
| D7 | Elevator |
| D8 | Rudder |
| D9 | ESC |
| D10 | Status LED |

The mission is picked with the console (`mission 3`) and saved in flash.

## Sensor notes

* **TF‑Luna** (if used instead of a VL53L1X): tie its pin 5 (configuration) to GND to select I2C mode
  (address 0x10). It needs a 5 V supply; its I/O is 3.3 V.
* **BMP581**: address 0x47 (the driver also tries 0x46).
* **ICM‑42688‑P on I2C** (XIAO): address 0x68 (AP_AD0 low).
* **Folding landing gear** (only with `gear_type 2`; Nano ESP32): **one**
  gear servo on **D1** drives both legs (1000 µs up, 2000 µs down,
  `GEAR_UP_US`/`GEAR_DOWN_US`). In the recommended layout it is an **ES9051**
  (the control surfaces' servo) lying under the floor on the centre line just
  ahead of the two hinges; a double horn moves both hinge arms through two
  ball links about 15 mm long, all inside the gear bay. Pick the horn and
  arm lengths so the servo's 90° (1000–2000 µs) turns the hinges through
  their 106°: arm radius about 0.85 × horn radius. There is no down-lock
  switch: the gear's position is read from the **servo's own
  potentiometer**. Open the servo, solder a thin wire to the potentiometer's
  centre (wiper) pin and bring it out as a 4th wire (an SG90 is the easiest
  to open; on the ES9051 check the wiper swings with the output first). If
  the wiper cannot be reached, an **AS5600** magnetic angle sensor on one
  hinge pin with its analog OUT gives the same kind of signal. Because one
  servo moves both legs, a jam on either leg shows. The pot sits across the
  servo's 5 V, so feed the wire through a **33 kΩ / 47 kΩ divider**
  (5 V → 2.9 V) to **A3**. Calibrate once on the bench with the plane held
  off the ground: console `gear cal` drives the gear up and down and stores
  both readings (`gear_fb_up`, `gear_fb_down`). In flight the gear counts as
  down and locked at 90 % of that travel, and as jammed if it has not got
  there `gear_transit_s` + 0.5 s after the command. A retraction that jams
  is lowered again and stays down for the flight. If the wire breaks
  (reading far outside the calibrated travel) the gear falls back to the
  travel time. The legs press onto hard stops in a landing (the ground force
  passes the hinge on the down-stop side), so the servo carries no landing
  load; the geometry is in the landing gear workbench linked from the build
  plan.
* **Rangefinder**: either the TF‑Luna (0.2–8 m) or the much cheaper
  **VL53L1X** time-of-flight sensor (address 0x29, 3.3 V, about 4 cm to
  1.3 m in sunlight in the short mode the driver uses, 4 m in the dark). The
  firmware finds whichever is fitted. 1.3 m covers the flare, which starts
  at about 1 m; above that the barometer is used, as with the TF‑Luna in
  bright sun. Peel off the protective film; aim it straight down through a
  hole in the floor, no window in front of it.
* **Static barometer**: a BMP581 (0x47), or a second **BMP280** with SDO to
  3.3 V (0x77) — two BMP280s from one cheap pack then serve as the static
  (0x77) and pitot (0x76) barometers.
* **INA226 current/voltage monitor** (address 0x40, optional): replaces the
  Hall current sensor on A6 and the battery divider on A0. Wire it into the
  battery + lead before the fuse (VBUS to the battery side). On the cheap
  "20 A" boards solder the battery wires straight to the shunt pads, and set
  `ina_shunt_mohm` to the shunt's marking (R002 = 2). A board with an R100
  (100 mΩ) shunt only reads 0.8 A — replace the shunt.
* **Bidirectional (3D) ESC for reverse-thrust braking**: a BLHeli_S or AM32
  ESC set to "Bidirectional" (BLHeliSuite through a USB linker, or any
  Arduino Uno/Nano running the BLHeli 4-way interface). Set `esc_3d 1`: the
  ESC then stops at 1500 µs, runs forwards above and backwards below.
  **Never set `esc_3d 1` with a normal ESC, or `esc_3d 0` with a 3D ESC**:
  either way "motor off" would be wrong. Check on the bench with the
  propeller off.
* **Pi Zero power switch** (optional): a high-side switch in the Pi's 5 V
  feed — an AO3401 P-MOSFET with a 2N7002 (or a 10 kΩ/NPN) driving its
  gate, or a TPS22918 load-switch board — controlled from **D2**
  (`#define PIN_PI_POWER D2`, which drops the RC PPM input). The flight
  computer turns the Pi off after `pi_off_s` (120 s) of ground idle and back
  on when anything starts; console `pi on|off`.
* **Redundant sensors** (all on the same I2C bus, all optional; see
  [redundancy.md](redundancy.md)):
  * **ICM‑20948 backup IMU**: address **0x69** (AD0 high) so it never
    clashes with an I2C main IMU; its compass (AK09916) appears at 0x0C.
    Mount it on the FC shelf next to the main IMU, axes parallel.
  * **BMP280 pitot barometer**: address 0x76 (the driver also tries 0x77).
    Its port goes to the pitot tube with a short silicone tube; seal it with
    a drop of silicone so the only air path is the tube.
  * **QMC5883L boom compass**: address 0x0D, inside the tail boom ≥ 25 cm
    behind the battery and ESC wires. Run SDA/SCL as two twisted pairs (each
    with a ground) and use 2.2 kΩ pull-ups at the flight controller; at
    40–60 cm the bus is still fine at 400 kHz. Boards sold as "QMC5883L" are
    sometimes a QMC5883P (address 0x2C) — the boot message says so.
  * Any of these may be mounted on edge or upside down: set
    `BACKUP_IMU_AXES` / `BOOM_MAG_AXES` in `board_config.h` (hal/orient.h).
* **Power**: the Arduino Nano ESP32 takes **6–21 V on VIN**, so feed it
  straight from the 3S pack (through the avionics fuse); 5 V on VIN is below
  its range. The XIAO ESP32-S3 and DevKit boards take 5 V on their 5V pin.
  Servos run from a separate 5 V switching BEC; never feed anything into 3V3.
  Join all grounds at one point.
* **Current sensor (optional)**: a Hall or shunt module whose output is
  divided down to ≤ 3.3 V, on A6 (Nano ESP32) or GPIO 39 (DevKit). Set
  `curr_scale` (A per volt at the pin) and `curr_offset_v` (pin voltage at
  0 A). It feeds the power reading in the ground station and the
  best-cruise-speed calibration.
* Add a 470–1000 µF capacitor across the servo power rail. Servo current
  spikes are the most common cause of brown‑out resets in flight.

## LED patterns

| Status LED | Meaning |
|---|---|
| fast flicker | calibrating – keep the aircraft still and level |
| short blip each second | disarmed, ready |
| fast blink (4 Hz) | **armed – the motor will start in 1.5 s** |
| solid | armed / flying |
| Error LED solid | fault (see console `status`) |
| Error LED blinking | battery low |
