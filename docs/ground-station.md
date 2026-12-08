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
* **Demo**: a simulated plane inside the page, for trying the screens
  without anything else. (Open `ground/web/index.html` directly and the demo
  is offered too.)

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

Banners at the top, with beeps and (optionally) spoken alerts:

| Condition | Level |
|---|---|
| Battery below *warning* V/cell (Settings, default 3.5) or the flight controller's BATT_LOW | warning, beep every 12 s, "Battery low" |
| Battery below *critical* V/cell (default 3.3) or BATT_CRIT | critical, flashing, beeps every 2.5 s, "Battery critical. Land now." |
| Telemetry lost > 2 s | critical while armed |
| IMU failure, upset, RC lost, take-off abort, bad config | critical |
| Emergency landing / IMU-failure glide | critical |
| Barometer, rangefinder or airspeed failure, flight time, not level | warning |

**Silence** stops the sound for that alarm until it clears and comes back.
🔔 mutes everything.

The flight controller does not wait for the ground station. It has its own
battery thresholds (`batt_warn_v`, `batt_crit_v`) and lands by itself when
the battery is critical.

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
