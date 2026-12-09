# Wiring

All recommended sensors are **3.3 V** parts and the ESP32 boards are
**3.3 V only**. Never connect a 5 V signal to an ESP32 pin.

## Arduino Nano ESP32 (recommended)

| Pin | Connects to | Notes |
|---|---|---|
| D2 | RC receiver PPM out | interrupt input |
| D3 | Left aileron servo signal | |
| D4 | ESC signal | outputs "motor off" (1000 µs) from power‑up |
| D5 | Right aileron servo signal | |
| D6 | Elevator servo signal | |
| D7 | ARM switch → GND | **latching** toggle; ON = arm request |
| D8 | Status LED (+330 Ω) | patterns in the table below |
| D9 | Rudder servo (+ nose‑wheel steering) | |
| D10 | ICM‑42688‑P CS | SPI |
| D11 / D12 / D13 | ICM‑42688‑P SDI / SDO / SCLK | SPI MOSI / MISO / SCK |
| A0 | Battery divider midpoint | 47 kΩ from battery +, 10 kΩ to GND |
| A1 / A2 / A3 | Mission DIP switches → GND | bit 0 / 1 / 2 |
| A6 | Current sensor (optional) | ≤ 3.3 V |
| A4 / A5 | I2C SDA / SCL | BMP581, TF‑Luna, MS4525DO, ICM‑20948 backup IMU, BMP280 pitot barometer, QMC5883L boom compass |
| 3V3, GND | Sensor power | |
| on‑board RGB (red) | Error LED | |

Mission switches (ON = switch closed to GND):

| A3 A2 A1 | Mission |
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

* **TF‑Luna**: tie its pin 5 (configuration) to GND to select I2C mode
  (address 0x10). It needs a 5 V supply; its I/O is 3.3 V.
* **BMP581**: address 0x47 (the driver also tries 0x46).
* **ICM‑42688‑P on I2C** (XIAO): address 0x68 (AP_AD0 low).
* **Folding landing gear** (only with `gear_type 2`; Nano ESP32): gear servo
  on **D1** (1000 µs up, 2000 µs down, `GEAR_UP_US`/`GEAR_DOWN_US`), down-lock
  microswitch from **D0** to GND (closed = down and locked). Without a switch
  set `PIN_GEAR_DOWN -1`; the gear then counts as down after `gear_transit_s`.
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
