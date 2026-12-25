# Wiring

All recommended sensors are **3.3 V** parts and the ESP32 boards are
**3.3 V only**. Never connect a 5 V signal to an ESP32 pin.

The v1 aircraft flies on the **ESP32-S3-DevKitC-1** (below); the Arduino
Nano ESP32, which has the same ESP32-S3 chip, is the alternative (further down).

## ESP32-S3-DevKitC-1 N16R8: the v1 aircraft (`DEVKITC1_V1`)

The flight computer: Espressif's ESP32-S3-DevKitC-1 with the
ESP32-S3-WROOM-1-N16R8 module (PCB antenna at the module's end, 16 MB flash,
8 MB octal PSRAM). In the Arduino IDE pick **ESP32S3 Dev Module**, PSRAM
**OPI PSRAM**, Flash Size **16MB**; the v1 profile is then on by default
(Wi-Fi telemetry, Pi link and power switch, gear servo and position, boom
compass on its own bus). `-DDEVKITC1_V1=0` builds a bare bench board (USB
telemetry, RC PPM on GPIO39, every sensor on one bus). A compile-time
pin check stops the build if two functions end up on one pin
(`src/pin_check.h`).

**Power: 5 V on the 5V pin from its own MP1584 buck ("buck C", set to
5.1 V)** off the avionics branch, separate from the servo buck (A) and the
switched Pi buck (B). The DevKitC-1 has its own 3.3 V regulator but, unlike the Nano, cannot
take the 3S pack directly. The USB console is the port marked **UART**
(GPIO43/44, through the board's USB-to-UART bridge). Espressif lists USB and the 5V pin as mutually
exclusive supplies: pull the avionics fuse before plugging USB in on the bench.

**Mounting for radio range.** Lengthwise on top of the flight-controller
shelf (280–350 mm from the nose), components up, USB ports forward and the
module's PCB antenna end aft, overhanging the back of the Pi by about 10 mm,
so nothing conductive lies under the antenna and it sits as far as the pod
allows from the motor, the ESC, the battery leads and the wing spar. Keep
wires, the camera ribbon and any carbon at least 15 mm from the antenna end.

| GPIO | Connects to | Notes |
|---|---|---|
| 1 | Gear servo potentiometer wiper | through a 33 kΩ / 47 kΩ divider (5 V → 2.9 V); ADC1 |
| 2 | Free (ADC1) | a battery divider only with `-DPIN_BATTERY=2`; the INA226 is the battery source |
| 4 | Left aileron servo | |
| 5 | Right aileron servo | |
| 6 | Elevator servo | |
| 7 | Rudder servo (and the tail wheel, linked to it) | |
| 8 / 9 | I2C bus 1: SDA / SCL | BMP280 static 0x77, BMP280 pitot 0x76, INA226 0x40, VL53L1X 0x29, ICM-20948 0x69 (its compass 0x0C) |
| 10 | ICM-42688-P CS | SPI |
| 11 / 13 / 12 | ICM-42688-P SDI / SDO / SCLK | SPI MOSI / MISO / SCK (the S3's FSPI defaults) |
| 14 | ESC signal | **silent until the parameters are loaded**, then "motor off": 1000 µs, or 1500 µs with `esc_3d 1` |
| 15 / 16 | I2C bus 2: SDA / SCL | boom compass only (QMC5883L 0x0D or QMC5883P 0x2C), 2.2 kΩ pull-ups at the flight controller |
| 17 | Pi Zero RX (GPIO15, pin 10) | `PIN_PI_TX`: VIO link (STATE and IMU to the Pi) |
| 18 | Pi Zero TX (GPIO14, pin 8) | `PIN_PI_RX`: VIO link, 460800 baud, 3.3 V both sides |
| 21 | Gear servo (ES9051) | PWM; powers up at "down"; used only with `gear_type 2` |
| 39 | RC receiver PPM (if one is ever fitted) | |
| 40 | ARM switch → GND | **latching** toggle; ON = arm request |
| 41 | Status LED (+330 Ω) | patterns in the table below |
| 42 | Pi Zero power switch (gate driver) | `PIN_PI_POWER` |
| 47 | Error LED (+330 Ω) | the on-board RGB LED is an addressable one, not a plain output |
| 5V, GND | 5 V BEC | never the 3S pack |
| 3V3, GND | Sensor power | |

Left alone: GPIO35–37 (the module's octal PSRAM), 19/20 (native USB),
43/44 (the console), 38/48 (the on-board RGB LED: v1.1 boards use 38, v1.0
boards 48), 0/3/45/46 (strapping pins; 0 is the BOOT button). That leaves one
clean pin (2), so there is no room for mission DIP switches (missions are set
from the ground station), a Hall current sensor (the INA226 measures the
current) or a telemetry radio UART (`TELEM_UART 1` refuses to build; use
Wi-Fi). GPIO3 is usable with care if a pin is ever needed.

## Alternative: Arduino Nano ESP32 (`NANO_ESP32_V1`)

The Nano ESP32 builds the v1 profile unless told otherwise: Wi-Fi telemetry
(`TELEM_UART 2`), the Pi Zero power switch on D2, the Pi's VIO link on
A0/D0, the landing-gear servo on D1 with its position on A3, and the boom
compass on its own I2C bus (A6/A7).
Build with `-DNANO_ESP32_V1=0` for a bare bench board (USB telemetry, RC PPM
on D2, every sensor on one bus). A compile-time check stops the build if two
functions end up on one pin (`src/pin_check.h`).

| Pin | Connects to | Notes |
|---|---|---|
| D0 | Pi Zero TX (GPIO14, pin 8) | `PIN_PI_RX`: VIO link, 460800 baud, 3.3 V both sides |
| D1 | Gear servo (ES9051) | PWM; powers up at "down"; used only with `gear_type 2` |
| D2 | Pi Zero power switch (gate driver) | `PIN_PI_POWER D2`; the RC PPM input is off |
| D3 | Left aileron servo | |
| D4 | ESC signal | **silent until the parameters are loaded**, then "motor off": 1000 µs, or 1500 µs with `esc_3d 1` |
| D5 | Right aileron servo | |
| D6 | Elevator servo | |
| D7 | ARM switch → GND | **latching** toggle; ON = arm request |
| D8 | Status LED (+330 Ω) | patterns in the table below |
| D9 | Rudder servo (and the tail wheel, linked to it) | |
| D10 | ICM-42688-P CS | SPI |
| D11 / D12 / D13 | ICM-42688-P SDI / SDO / SCLK | SPI MOSI / MISO / SCK |
| A0 | Pi Zero RX (GPIO15, pin 10) | `PIN_PI_TX`: VIO link (STATE and IMU to the Pi) |
| A1 / A2 | Mission DIP switches → GND | bit 0 / 1, optional |
| A3 | Gear servo potentiometer wiper | through a 33 kΩ / 47 kΩ divider (5 V → 2.9 V); ADC1 |
| A4 / A5 | I2C bus 1: SDA / SCL | BMP280 static 0x77, BMP280 pitot 0x76, INA226 0x40, VL53L1X 0x29, ICM-20948 0x69 (its compass 0x0C) |
| A6 / A7 | I2C bus 2: SDA / SCL | boom compass only (QMC5883L 0x0D or QMC5883P 0x2C), 2.2 kΩ pull-ups at the flight controller |
| VIN | 3S pack through the avionics fuse | 6–21 V; never 5 V |
| 3V3, GND | Sensor power | |
| on-board RGB (red) | Error LED | |

On the bench board (`NANO_ESP32_V1=0`) D2 is the RC receiver's PPM input,
A6 takes an optional Hall current sensor and the boom compass shares the
main I2C bus. The telemetry-radio build (`TELEM_UART 1`) uses D0/D1 as the
UART, so it needs `-DPIN_MISSION_2=-1 -DPIN_GEAR_SERVO=-1 -DPIN_GEAR_FB=-1`
(the pin check says so if they are missing).

Mission switches (ON = switch closed to GND; on the AVR Nano bit 2 stays on A3).
On the v1 aircraft D0 carries the Pi link, so only bits 0 and 1 have
switches: mission 4 is chosen from the ground station. The bench board keeps
bit 2 on D0. The v1 aircraft measures the battery with the INA226 only (no
divider pin).

| bit 2 (D0) A2 A1 | Mission |
|---|---|
| 0 0 0 | 0 – none (bench mode, will not arm) |
| 0 0 1 | 1 – calibrate (arm switch re‑runs sensor calibration) |
| 0 1 0 | 2 – taxi straight, stop |
| 0 1 1 | 3 – take‑off → circuit → land |
| 1 0 0 | 4 – take‑off → orbit → land |

## Sensor notes

(Pins below are the DevKitC-1's; the Nano's are in brackets.)

* **I2C buses and recovery.** Bus 1 (GPIO8/9; A4/A5) carries every I2C sensor except
  the boom compass, which has bus 2 (GPIO15/16; A6/A7) to itself: its 45 cm lead is the
  most likely part of the wiring to fail, and a fault there can no longer
  take the barometers, the rangefinder and the battery monitor down with
  it. The firmware counts failed transfers per bus; after 8 in a row it
  frees the bus (clocks SCL until a stuck device releases SDA, sends a STOP,
  restarts the controller), at most every 250 ms, also at power-up. On the
  ground, disarmed, sensors that stopped answering are restarted every 5 s.
  Run the boom lead as two twisted pairs (SDA with GND, SCL with GND); drop
  `I2C_CLOCK_HZ` to 100 kHz if it reads errors.
* **Static barometer**: BMP280 with SDO to 3.3 V (**0x77**), under a printed
  cap sealed over it and tubed to two static holes on the pod sides. It only
  ever uses 0x77, so a missing static sensor can never pick up the pitot one.
  (A BMP581 at 0x47/0x46 is found first if fitted.)
* **Pitot barometer**: BMP280 with SDO to GND (**0x76**), only that address.
  Its port goes to the pitot tube with a short silicone tube; seal it with a
  drop of silicone so the tube is the only air path. Zero it with the pitot
  covered (console `aszero`); it is also re-zeroed during each arming warning
  if the readings are steady.
* **Rangefinder**: **VL53L1X** (0x29, 3.3 V), short mode: about 4 cm to 1.3 m
  in sunlight, 4 m in the dark, 40 readings a second, stopped above 6 m in cruise.
  Peel off the protective film; aim it straight down through an 8.7 mm hole
  in the floor, no window. A TF-Luna (0x10, 0.2–8 m) is also found if fitted:
  tie its pin 5 to GND for I2C mode; it needs 5 V, its I/O is 3.3 V.
* **INA226** (0x40): battery side to VBUS and IN+, ESC side to IN−. Solder
  the battery wires straight to the shunt pads and set `ina_shunt_mohm` to
  the shunt's marking. **Bench check before the first power-up: the shunt
  must read R002 (2 mΩ).** Many cheap boards ship with R100 (100 mΩ), which
  reads only 0.8 A full scale and would burn at flight currents: replace it.
  With an INA226 fitted the firmware takes voltage and current only from it.
* **Boom compass**: QMC5883L (0x0D) or QMC5883P (0x2C) on bus 2, inside the
  tail boom at least 25 cm from the battery and ESC wires, tail-servo leads
  twisted and on the opposite wall. The boot message names the chip found.
  Check the axes with the console `sensors` command (nose north, level: x
  positive, y near 0, z positive in the northern hemisphere); set
  `BOOM_MAG_AXES` in `board_config.h` if it is mounted another way.
* **ICM-20948 backup IMU**: address **0x69** (AD0 high); its compass (AK09916)
  appears at 0x0C. On the FC shelf next to the main IMU, axes parallel. Any
  of the redundant sensors may sit on edge or upside down: set
  `BACKUP_IMU_AXES` / `BOOM_MAG_AXES` (hal/orient.h).
* **Folding landing gear** (`gear_type 2`): **one** ES9051 on **GPIO21** (D1) drives
  both legs through two short ball links (1000 µs up, 2000 µs down,
  `GEAR_UP_US`/`GEAR_DOWN_US`), lying under the floor between the hinges.
  Pick the horn and arm lengths so the servo's 90° turns the hinges through
  their 106° (arm radius about 0.85 × horn radius). **Trim the two end
  pulses so the servo just reaches each hard stop**: if it is driven past a
  stop it stalls there for the whole flight, heats up and loads the servo
  supply. The position comes from the **servo's own potentiometer**: open
  the servo, solder a thin wire to the pot's centre (wiper) pin, bring it out
  as a 4th wire through a **33 kΩ / 47 kΩ divider** to **GPIO1** (A3). That reads the
  servo, not the leg, so a broken link still reads "down"; an **AS5600** on
  one hinge pin (analog OUT to the same pin) reads the real leg angle. Calibrate once
  on the bench with the plane held off the ground: `gear cal` drives the
  gear up and down and stores both readings (`gear_fb_up`, `gear_fb_down`).
  In flight the gear counts as down and locked at 90 % of that travel and as
  jammed if it has not got there `gear_transit_s` + 0.5 s after the command;
  a retraction that jams is lowered again and stays down. With a broken
  wire (a reading far outside the calibrated travel) it falls back to the
  travel time. The geometry is in the landing gear workbench.
* **Bidirectional (3D) ESC for reverse-thrust braking**: a BLHeli_S or AM32
  ESC set to "Bidirectional" (BLHeliSuite through any Arduino Uno/Nano
  running the 4-way interface). Set `esc_3d 1`: the ESC then stops at
  1500 µs, runs forwards above and backwards below. **Never set `esc_3d 1`
  with a normal ESC, or `esc_3d 0` with a 3D ESC.** The ESC pin sends no
  pulses at all until the parameters are loaded, so the ESC sees nothing
  rather than a wrong "off" while the board starts; the boot message says
  "ESC: bidirectional" when `esc_3d` is 1. Check on the bench with the
  propeller off.
* **Pi Zero power switch**: a high-side switch in the Pi's 5 V feed (AO3401
  P-MOSFET with a 2N7002 driving its gate, or a TPS22918 load-switch board)
  on **GPIO42** (D2). The flight computer shuts the
  Pi down after `pi_off_s` (120 s) of ground idle, cuts its power once it has
  halted, and switches it back on when a mission is chosen, on `prepare`, or
  when anything starts ([vio.md](vio.md)); console `pi on|off`.
* **Pi VIO link**: Pi GPIO14 (TX, header pin 8) to GPIO18 (D0), Pi GPIO15 (RX,
  pin 10) to GPIO17 (A0), and a ground wire beside them. Both are 3.3 V logic: no
  level shifter. Keep the pair twisted and away from the ESC wires. The link
  carries the IMU to the Pi and VIO results back (`docs/vio.md`); it is
  silent while the Pi is off, and `vio_enable 0` stops it altogether.
* **Power**: the DevKitC-1 takes **5 V on its 5V pin** from its own buck, never
  the 3S pack. (The Nano ESP32 takes 6–21 V on VIN, straight from the pack
  through the avionics fuse.) Servos run from their own 5 V
  switching buck (five servos; keep it under 1.5 A); the Pi from a second
  one. Never feed anything into 3V3. Join all grounds at one point. Put a
  470–1000 µF capacitor across the servo rail: servo current spikes are the
  most common cause of brown-outs in flight.
* **Current sensor on A6** (bare Nano bench build only, no INA226): a Hall or shunt
  module divided down to ≤ 3.3 V. Set `curr_scale` (A per volt) and
  `curr_offset_v` (pin voltage at 0 A).

## Seeed XIAO ESP32-S3 (smallest)

| Pin | Connects to |
|---|---|
| D0 | Battery divider |
| D1 | ARM switch → GND |
| D2 | RC PPM |
| D3 | Left aileron |
| D4 / D5 | I2C SDA / SCL (**IMU on I2C** at 0x68 and every other sensor) |
| D6 | Right aileron |
| D7 | Elevator |
| D8 | Rudder |
| D9 | ESC |
| D10 | Status LED |

The mission is picked with the console (`mission 3`) and saved in flash.

## LED patterns

| Status LED | Meaning |
|---|---|
| fast flicker | calibrating – keep the aircraft still and level |
| short blip each second | disarmed, ready |
| fast blink (4 Hz) | **take-off countdown – the motor is about to start** |
| two blips a second | arm request accepted, waiting until everything is ready (motor off) |
| solid | armed / flying |
| Error LED solid | fault (see console `status`) |
| Error LED blinking | battery low |
