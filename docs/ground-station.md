# Ground station

`ground/` is the ground-control program: live telemetry, warnings, commands,
manual control, camera, logging and replay. A small Python program talks to
the aircraft. It serves the screen to any browser on the same computer,
or to a tablet on the same network. The page has no internet dependencies,
so it works at the flying field.

```
 aircraft ──USB / radio / UDP──►  ground/gcs.py  ──WebSocket──►  browser
 (firmware or sim/sil.py --gcs)   logs, camera, commands         screens
```

## Start

```bash
pip install -r ground/requirements.txt       # aiohttp, pyserial
python3 ground/gcs.py                        # opens http://localhost:8080
```

Then click **Connection…** and choose:

* **USB / telemetry radio**: pick the serial port. Use 115200 for a USB
  cable and 57600 for a SiK-type radio (set `TELEM_UART 1` in
  `firmware/AircraftControl/src/board_config.h` for the radio).
* **Simulator**: click *Listen on UDP 14560* and run
  `python3 sim/sil.py --gcs` in a second terminal. The real flight code then
  flies the JSBSim model, and you can arm it, watch it fly the circuit, and
  take manual control, all from the screen.
* **Replay**: every session is logged to `ground/logs/*.tlm`. Pick one and it
  plays back at 1×, 2× or 5×.
* **Simulator in the browser**: the real flight software, compiled to
  WebAssembly, flying a stand-in plane inside the page. No Python needed:
  opening `ground/web/index.html` directly offers it too. See below.

Command-line shortcuts:

```bash
python3 ground/gcs.py --link serial:/dev/ttyUSB0@57600   # Linux radio
python3 ground/gcs.py --link serial:COM5                 # Windows USB
python3 ground/gcs.py --link udp                         # simulator
python3 ground/gcs.py --host 0.0.0.0                     # allow a tablet on the LAN
python3 ground/gcs.py --export-csv ground/logs/flight_20261208_101500.tlm
```

## Screens

**Simple mode** shows only what you need while flying:

* flight display (artificial horizon, autopilot target in magenta, speed and
  altitude tapes, heading)
* speed, direction, altitude and climb rate
* battery: voltage, %, per-cell voltage, with warnings
* motor: throttle, estimated RPM and thrust
* flight status in plain words, with any faults
* control-surface diagram
* command bar: mission, calibrate, **hold to arm**, disarm, photo, record
* camera view

**Developer mode** has one tab per sensor or subsystem. Each tab explains
what the sensor measures and its sign convention, and shows the values with
units and 30 s live charts:

* Overview, Attitude
* IMU, Altitude & barometer, Rangefinder, Airspeed, Battery, GPS & map,
  Camera & vision
* Motor & ESC, Control surfaces, RC & manual input
* Health & faults (all 12 fault flags), Events, Console (all serial
  commands), Parameters (read / set / save to flash), Link (message rates,
  damaged frames, log file), Settings

The ☀ button switches to a high-contrast theme for bright sunlight.

## Warnings

Modelled on airliner alerting. Red **warnings** light MASTER WARNING, play a
repeating triple chime and a voice callout. Amber **cautions** light MASTER
CAUTION with a single chime. Click an annunciator to silence what is active
now; 🔔 mutes everything. The most important alert is also written large on
the flight display, and the airspeed tape has red (stall), amber (low) and
red (overspeed) bands. Thresholds are in Settings; the stall speed comes from
the weight & balance calculator.

| Alert | Level | Condition (airborne unless noted) | Callout / sound |
|---|---|---|---|
| STALL | warning | airspeed < 1.05 × stall speed (corrected for bank), or LOW_ENERGY from the flight controller (no pitot) | "Stall, stall" + stick shaker |
| AIRSPEED LOW | caution | airspeed < 1.25 × stall speed | "Airspeed low" |
| OVERSPEED | warning | airspeed > Vne | "Overspeed" + clacker |
| PULL UP | warning | sinking > 1.5 m/s with < 4 s (2 s on approach) to the ground | whoop-whoop "Pull up" |
| TERRAIN | warning | rangefinder shows the ground rising > 2 m/s below 8 m | "Terrain, terrain" |
| TOO LOW | caution | < 3 m above ground outside take-off/landing | "Too low, terrain" |
| SINK RATE | caution | sink > limit (3 m/s) below 50 m | "Sink rate" |
| DON'T SINK | caution | losing height in the climb after take-off | "Don't sink" |
| BANK ANGLE | warning | bank > limit (45°) | "Bank angle" |
| G LIMIT | warning | load factor > limit (3 g) from the IMU | "Over G" |
| ALTITUDE LIMIT | warning | above the maximum altitude (120 m) | "Altitude" |
| ALTITUDE deviation | caution | > 8 m from the target in cruise/orbit | "Altitude" |
| BATTERY CRITICAL / LOW | warning / caution | per-cell thresholds or the flight controller's flags | "Battery critical, land now" / "Battery low" |
| MOTOR FAILURE / CHECK MOTOR | warning | high throttle but no RPM (ESC telemetry) or sinking nose-up | "Motor failure" |
| OBSTACLE AHEAD | warning | detection within ±15° and 40 m | "Obstacle ahead" |
| TELEMETRY LOST / weak | warning (armed) / caution | no data > 2 s / > 0.7 s | "Telemetry lost" |
| Flight-controller faults | warning / caution | IMU, upset, control lost, take-off abort, bad config / baro, rangefinder, airspeed, flight time, not level | spoken for warnings |
| EMERGENCY LANDING, IMU-failure glide | warning | phase | spoken |
| CONTROL LIMIT | caution | a surface at full travel for 2 s | chime |
| HIGH VIBRATION | caution | vertical accelerometer > 4 m/s² rms | chime |
| GPS LOST | caution | GPS data stopped | "GPS lost" |
| CPU busy | caution | flight computer > 80 % of each cycle | chime |
| Advisories | info | no pitot (limited stall warning), calibration running, you are flying, recording | — |

Also: "Take off" at the take-off roll, the cavalry-charge "Autopilot
disconnect" when manual control takes over, and "ten, five, three, two, one"
metre callouts on landing.

The flight controller never waits for the ground station. It has its own
battery thresholds and low-energy protection, and lands by itself when the
battery is critical.

## Manual control

Click **🎮 Manual**, then **Take control** (the plane must be armed). Input
sources:

* **Keyboard**: W/S nose down/up, A/D roll, Q/E yaw, R/F throttle.
  Esc or Space gives control back.
* **Gamepad** (mode 2): left stick throttle/yaw, right stick pitch/roll.
* **On-screen sticks**: mouse or touch.

*Max deflection* scales the stick range, which is useful with a keyboard.
Throttle starts at the current value, so taking over never cuts or jumps the
motor. Releasing control, closing the panel, switching windows or a frozen
browser all hand control back to the autopilot within 0.5 s. See
[telemetry-protocol.md](telemetry-protocol.md#manual-control-safety-rules)
for all the rules.

Manual control is **direct** (no stabilisation), like an RC transmitter.
Telemetry radios add 50–200 ms of delay, so keep a real RC transmitter as
the safety pilot. It always has priority.

## Simulator in the browser

`ground/web/static/sim/` contains the flight core compiled to WebAssembly
(`sim/wasm/build.sh`) and a six-degree-of-freedom model of the stand-in plane.
The aerodynamics are exported from the same JSBSim file the PC simulator uses
(`sim/wasm/export_aircraft.py`); the page also models propeller and motor,
battery, landing gear, servo lag, wind, turbulence and sensor noise. The
screen talks to it only through the telemetry protocol, exactly as it would
to the real plane.

The **🧪 Simulator** button opens the controls:

* time ×1 / ×2 / ×4, reset the plane to the runway, power-cycle the flight
  computer;
* wind, direction, turbulence;
* which sensors are fitted (pitot, rangefinder, GPS, ESC telemetry, camera
  with obstacle detector);
* failures to inject: IMU, barometer, rangefinder, airspeed, GPS, motor, link;
* a plane that differs from the model: mass, balance point, aileron/elevator
  effectiveness, warped wing, battery size, link delay;
* one-click scenarios: low battery, motor failure, gusty day, tail-heavy, weak
  controls + warped wing.

When the XFLR5 model replaces the stand-in, re-run
`python3 sim/wasm/export_aircraft.py <name>` and both simulators fly it.

**Developer → IMU dead reckoning** (simulator only) integrates the simulated
IMU into speed and position the way an inertial navigator would, and compares
the result with the simulator's true position. It shows how fast the error
grows.

## Wi-Fi instead of a radio

Set `TELEM_UART 2` in `board_config.h` (ESP32 boards). By default the plane
is an access point **AircraftControl** (password `flyplane1`; change it with
`wifi ap NEWPASSWORD`). Connect the laptop to it, then in the ground station
choose *Listen on UDP 14560*. Or put both the plane and the laptop on a phone
or laptop hotspot with `wifi join SSID PASSWORD`. Type `wifi` on the USB
console to see the IP address, signal strength and whether the ground
station has been heard.

Range is the limit: with the ESP32's small PCB antenna, expect roughly
50–150 m in the open. More with an external antenna (the XIAO ESP32-S3 has a
connector) or a field router with good antennas on the ground side. Beyond
the link range the plane carries on with its mission, and manual control
hands back to the autopilot.

## Camera

Any camera that serves an MJPEG stream over Wi-Fi works. The simplest
option is an **ESP32-CAM** or a **Seeed XIAO ESP32-S3 Sense** running the
standard Arduino *CameraWebServer* example, powered from the flight battery
through a 5 V BEC. It runs separately from the flight controller, so a
camera crash cannot affect flying.

1. Flash *CameraWebServer* with your Wi-Fi details (or set it up as an access
   point and connect the laptop to it).
2. In **Developer → Settings**, enter the stream URL
   (`http://<camera-ip>:81/stream`) and optionally the photo URL
   (`http://<camera-ip>/capture`).
3. **Developer → Camera → Start camera.**

The ground station holds the only connection to the camera (the stock ESP32
server allows just one viewer) and shares it with every screen and the
recorder:

* **Photo** saves the camera's full-resolution still to `ground/media/`, or
  the current video frame if there is no photo URL.
* **Record** saves the stream. When ffmpeg is installed, the video is
  converted to MP4 when you stop. Otherwise it stays as `.mjpeg`, which VLC
  plays.

Wi-Fi range from an ESP32 is roughly 50–150 m in the open. For longer range,
an analogue FPV camera and video transmitter with a USB receiver on the
laptop is the usual approach. Recording onboard to the camera's SD card is
another option.

### Obstacle avoidance (later)

**Vision on the ground station.** The camera already streams to the laptop,
so detection can run there (a laptop runs a small detector such as
YOLO-nano at tens of frames per second). The catch is delay:

| Step | Typical delay |
|---|---|
| ESP32-CAM capture + JPEG + Wi-Fi | 100–250 ms |
| detection on the laptop | 20–60 ms |
| command back over the link | 20–100 ms |
| **total** | **~0.15–0.4 s → 2–6 m travelled at 15 m/s** |

That works for big, slow decisions ("tree ahead in 60 m: climb or turn
away"), not for last-second dodging. It also stops working when the link
drops, so the onboard failsafes stay in charge. The ground station already
accepts and draws detections (`OBS` messages); the browser simulator has a
simulated detector and obstacles. The next step is a detector process in
`gcs.py` plus "avoid" commands (climb / turn) that the flight core accepts
within strict limits.

The other options below put the processing on the plane:

The *Camera & vision* tab already displays detections (`OBS` messages:
class, confidence, bearing, elevation, distance) and draws boxes over the
video. Producing them needs an onboard computer, because the ESP32 flight
controller is far too small for vision:

* **Raspberry Pi Zero 2 W / Pi 5 + camera** running a small detector
  (e.g. YOLO-nano / MobileNet-SSD with TFLite/NCNN). Expect a few frames
  per second on a Zero 2 W and 10–30 fps on a Pi 5, more with a Hailo or
  Coral accelerator.
* **OpenMV / ESP32-S3 with ESP-DL**: very light. Fine for simple things like
  "ground or sky in this region", too weak for general object detection.
* **Distance sensors** are often more reliable than a single camera for
  "don't hit it". Examples: a forward ToF array (VL53L5CX, 4 m), a longer
  lidar (TF-Mini, 12 m), or a stereo / depth camera (OAK-D Lite). A camera
  alone cannot measure distance directly.

Avoiding obstacles also requires the flight controller to know where it
is (GPS) and to accept steering commands from the companion computer. That
is a later step, after GPS. Until then, detections are shown for awareness
only.

## Files

```
ground/gcs.py            program: links, logging, camera, WebSocket server
ground/protocol.py       telemetry encoder/decoder (matches the firmware)
ground/web/index.html    the screen
ground/web/static/       app.js (all screen logic, demo plane), style.css
ground/logs/             telemetry logs (*.tlm), CSV exports
ground/media/            photos and videos
ground/settings.json     your settings (battery, motor/prop, camera URLs)
```
