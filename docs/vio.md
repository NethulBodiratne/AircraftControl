# Camera navigation (visual-inertial odometry)

The Pi Zero 2 W in the canopy runs **Basalt** monocular-inertial VIO on the
Camera Module 3 Wide, fed with the flight controller's IMU. The flight
controller turns the VIO output into a position, ground velocity, wind and
height estimate with its own navigation filter. No GPS, no optical-flow
sensor and no extra IMU are used; the barometers, the rangefinder, the pitot
and the compasses help when they work, but VIO runs without them.

The full plan, with the accuracy estimates and the test phases, is the
"AircraftControl – visual-inertial navigation plan" document. This page is
what is built and how to use it.

```
 ESP32-S3 (flight controller)                  Pi Zero 2 W (pi/vio)
 ─────────────────────────────                 ─────────────────────
 IMU 200 Hz ─────────── IMU frames ──────────▶ clock sync ─▶ Basalt ◀─ camera 20 fps
 phase, arming, quality ─ STATE 5 Hz ────────▶ start/stop,             (376×240 grey,
                                                power, restart           blade mask,
 nav filter (50 Hz) ◀──── VIO 20 Hz ─────────── pose, velocity          manual exposure)
   position, wind,  ◀──── HEALTH 1 Hz ──────── CPU, lag, drops ──▶ recorder (SD card):
   VIO scale/heading                                                  EuRoC frames + IMU,
 altitude estimator ◀─ VIO height (no baro)                          H.264 flight video
 telemetry: $NAV, $PI ─▶ ground station
```

## What runs where

| Part | Code | Notes |
|---|---|---|
| Link protocol | `firmware/AircraftControl/src/core/pilink.{h,cpp}` | Binary frames `A5 5A type len payload CRC16`. Shared by the firmware and the Pi program. |
| Navigation filter | `core/nav_filter.{h,cpp}` | 7 states: north/east position, air speed, wind north/east, VIO heading offset, VIO scale. Fixed-wing model (velocity = air speed along the heading + wind). Delayed VIO frames are applied at their own time from a 32-entry history. |
| Flight controller glue | `core/flight_controller.cpp` (`runNav`, `piState`) | Decides when the Pi runs, uses VIO height when the barometers cannot, arming checks. |
| Firmware UART | `app.cpp` (`piService`) | Pi on GPIO17 (TX) / GPIO18 (RX); on the Nano A0 / D0. 460800 baud. |
| Pi program | `pi/vio` | C++17: libcamera capture, blade mask, exposure, Basalt, clock sync, recorder, H.264 video, power control. |
| Simulation | `sim/vio_sim.py`, `sim/sil.py --vio` | A simulated Pi with realistic VIO errors in the JSBSim runs; 8 regression scenarios. |

## Low power

The Pi is the biggest electrical load after the motor and servos, so it only
works hard while the plane is armed:

| Flight controller state | Pi | Camera | VIO | Estimated Pi power (5 V side) |
|---|---|---|---|---|
| Ground idle longer than `pi_off_s` (120 s), and no mission chosen in the last `pi_hold_s` (10 min) | shut down, then **off** (power switch) | off | off | 0 |
| On the ground, not armed (`VIO_STANDBY`) | idle, CPU capped at 600 MHz, wakes 5 times a second for `STATE` | off | off | ~0.45–0.6 W (Wi-Fi on), ~0.35–0.45 W (Wi-Fi off) |
| Arm request to disarm (`VIO_RUN`), including the wait before take-off | 2 Basalt threads, CPU capped at 1000 MHz | 20 fps | light | ~1.5–2.1 W |
| `vio_enable 0` | idle or off | off | off | as standby; the IMU stream and `$NAV`/`$PI` are not sent |

Everything else that saves power:

* **Light Basalt by default** (`vio_quality 2` = auto): about 50 features,
  a 3-frame window. Medium (about 100 features) only switches in while
  fewer than 2 × `vio_min_features` are tracked, and back to light above
  4 × (`vio_quality 0` forces light always).
* **Small image**: the ISP scales the binned sensor mode down to 376 × 240
  greyscale; the CPU never touches a full-size frame. The flight video goes
  to the hardware H.264 encoder; the CPU only copies it.
* **CPU clock caps** (`standby_max_mhz`, `run_max_mhz`) with an on-demand
  governor: the clock drops between frames. Lower `run_max_mhz` in phase 4
  until `$PI` shows lag or dropped frames, then step back up.
* **No busy loops**: the program sleeps in `poll()` and wakes only on a UART
  byte, a camera frame, the encoder or a VIO result (Basalt's output thread
  signals an eventfd); its timer only paces the 5 Hz status and 1 Hz health.
  The flight controller likewise sleeps between its 200 Hz cycles.
* **No needless copies**: the video frames go to the H.264 encoder as the
  camera's own buffers (dmabuf, zero copy; it falls back to copying if the
  kernel refuses), the propeller mask reads the camera buffer and writes the
  VIO image in one pass and skips rows with no blade, and the recorder
  writes the IMU in 4 KB batches.
* **Single-precision Basalt** (Basalt's own default): the Cortex-A53 does
  four floats per NEON instruction against two doubles.
* **Heat**: at 75 °C (`thermal_step_c`) VIO drops to light and the camera
  to 15 fps, before the Pi's firmware throttles at 80 °C; the ground station
  shows "Pi hot". Under-voltage is reported the same way. Fit a small
  heatsink or a vent: about 2 W in a closed canopy.
* **Threads on fixed cores** (`pin_threads`), **buffer pools** for Basalt's
  images and IMU samples, and a preallocated ring of recorder frame slots.
  Details and measurements: [performance.md](performance.md).
* **The flight controller sends nothing** while the Pi is off, and sends IMU
  samples only in `VIO_RUN`.
* **OS set-up** (`pi/vio/scripts/setup-pi.sh`): Bluetooth, HDMI, audio, the
  activity LED and unused services off; the journal in RAM; optional
  `--no-wifi` (or `wifi_off_in_flight 1` to switch Wi-Fi off only from arming
  to disarm, keeping SSH on the ground).
* **Live video** (`live 1`) is off by default: sending costs Wi-Fi airtime
  and power (roughly 0.1–0.3 W more while the radio transmits, an
  estimate); `live_codec h264` adds no encoding work, `mjpeg` adds the JPEG
  encoder.
* **Optional savings** at the cost of features: `video 0` (no flight video,
  ~0.15–0.25 W), `record_frames 0` (no replay data), `fps 15` (less CPU; VIO
  is less robust in fast turns).

The power figures above are estimates from published Pi Zero 2 W
measurements, not measured on this aircraft yet. Measure them in phase 4:
with the plane on the bench and the INA226 fitted, compare `batt_a` with
`pi off`, in standby and in `VIO_RUN` (arm with the propeller off). On a
1000 mAh 3S pack (11.1 Wh) 2 W is about 18 % of the energy per hour; the
motor in cruise uses roughly 20–30 times more, so the Pi costs about 1–2
minutes of a 15-minute flight.

## Parameters (flight controller)

| Name | Default | Meaning |
|---|---|---|
| `vio_enable` | 1 | 0 off (camera never on), 1 use when available, 2 required to arm |
| `vio_quality` | 2 | 0 light (least power), 1 medium, 2 auto |
| `vio_min_features` | 15 | frames with fewer tracked features are not used |
| `vio_timeout_ms` | 500 | no usable VIO for this long = VIO lost (dead reckoning on air speed and the wind estimate) |
| `vio_max_pos_sd_m` | 30 | position uncertainty above this = position lost |
| `vio_use_alt` | 1 | fly on VIO height when no barometer works |
| `mag_blend_tau_s` | 120 | how slowly the compass pulls the VIO heading (VIO is smooth, the compass is absolute) |
| `pi_baud` | 460800 | link speed; must match `baud` in the Pi's config (restart to apply) |

Adding these parameters changed the stored parameter layout: after the
update the board starts from defaults once, so set your calibrated values
again (or load a saved parameter file from the ground station).

## What the navigation filter uses

| Sensor | Used for | Without it |
|---|---|---|
| VIO velocity (V frame) | position, ground speed, wind | dead reckoning: air speed along the heading + last wind; `NAV` mode 2, then 3 (lost) once `pos_sd` passes `vio_max_pos_sd_m` |
| Heading (gyro + compass) | VIO-to-north angle (VIO's own yaw drifts slowly) | gyro heading only: the whole map turns slowly; fine for a circuit, not for a far waypoint |
| Pitot air speed | air speed state, wind | air speed is estimated from VIO and the heading |
| Barometer climb rate | VIO scale (monocular VIO has a scale error of a few %) | the scale is frozen at 1 (distances a few % off) |
| Take-off roll distance | position on the roll | — |
| VIO height | height when the barometers cannot (see [redundancy.md](redundancy.md)) | — |
| Rangefinder | ground height near the ground (unchanged) | — |
| Runway fixes (`FIX`, below) | position and heading line on the way in; the newest counts most, however many came before | the position is as good as the odometry: a few metres off after a circuit |

## Pi program

```
pi/vio/
  src/app.cpp          poll() loop: link, run/standby, VIO output, health
  src/camera.cpp       libcamera: 376×240 grey for VIO (+1280×720 for video), locked focus, manual exposure
  src/blade_mask.cpp   propeller blades (the camera looks through the prop) → background
  src/exposure.h       short exposures (≤ 2 ms), metered on the ground, not the sky
  src/clock_sync.h     flight-computer time → Pi time from the IMU frames (minimum one-way delay, 2 s window)
  src/backend_basalt.cpp   Basalt light/medium; backend_null.cpp when built without Basalt
  src/runway_map.cpp   the ground seen from the camera, laid out from above
  src/runway_outline.cpp   the runway's outline in that map, and fitting it to a picture
  src/runway_watch.cpp when to learn, when to look, what to believe
  src/runway_task.cpp  its thread: poses, the newest picture, FIX and RUNWAY messages
  src/recorder.cpp     one folder per flight: EuRoC layout (replay in Basalt), vio.csv, state.csv, video.h264
  src/encoder.cpp      Pi hardware encoders: H.264 (/dev/video11), JPEG (/dev/video31) for live MJPEG
  src/live.cpp         live video to the ground station over UDP or TCP (live = 1; docs/ground-station.md, Camera)
  src/system.cpp       CPU %, temperature, clock, throttle flags; clock cap; Wi-Fi rfkill
  config/aircraft-vio.conf   every setting with its default
  scripts/setup-pi.sh  low-power OS set-up + service install
  scripts/build-pi.sh  build for the Pi in an arm64 container on a PC (Basalt is too big to compile on 512 MB)
  systemd/aircraft-vio.service
  tests/test_pi.cpp    clock sync, blade mask, exposure, frames, config, recorder, runway recognition on a made-up flight, link over a pty, live video packets (UDP, TCP)
```

Build and test on a PC (no Basalt, camera code compiled):

```bash
cmake -S pi/vio -B pi/vio/build && cmake --build pi/vio/build -j && ctest --test-dir pi/vio/build
```

For the Pi: `sh pi/vio/scripts/build-pi.sh` on a PC with Docker, copy the
`pi/vio` folder to the Pi, then `sudo sh pi/vio/scripts/setup-pi.sh` and
reboot. Put the camera-IMU calibration at `/home/pi/aircraft-vio/calib.json`
(phase 3). Without it the program still records but VIO does not start. Logs:
`journalctl -u aircraft-vio`.

### Ready before the take-off

The plane does not take off before the Pi is ready
([takeoff-landing.md](takeoff-landing.md), "Waiting until everything is
ready"). "Ready" is a bit in `HEALTH.mode` (32): VIO started with its
calibration, clocks synchronised, half a second of camera frames fed, the
exposure steady. It does **not** mean tracking, which is expected to need the
motion of the take-off roll. Bit 128 says why it will never be ready: no
camera or no calibration. The recording starts when the plane arms, not
during the wait.

### Power off without hurting the card

The flight computer does not just cut the 5 V. It sends `vio_req 3`
(`VIO_SHUTDOWN`); the Pi, asked twice and never while armed, stops, syncs,
answers with bit 64 and runs `poweroff_cmd` (`systemctl poweroff`). The power
goes 8 s after its last message; after 10 s without any answer, or 30 s in
all, it goes anyway. While the Pi has no power the flight computer's UART pins
are pulled low: an idle UART line is at 3.3 V and would feed the dead board.
On the bench with its own supply, set `poweroff_cmd` empty. The logic is
`core/pi_power.h`.

Check on the bench (not measured yet): the Pi's 5 V rail falls to about 0 V
when it is switched off; the time from power-on to ready; that 8 s is enough
to halt; and that VIO still starts well after standing still for a minute.

### How the Pi decides what to do

* `STATE` with `vio_req RUN` (from arming): CPU cap up, optionally Wi-Fi off,
  camera on, recording on, Basalt started; `VIO` frames with status `INIT`
  until Basalt initialises (it needs the motion of the take-off roll).
* `vio_req STANDBY`/`OFF` (disarmed): everything stops, files are flushed
  (`sync`), the CPU cap goes back down.
* `reset_seq` changes, or the flight controller switches light ↔ medium:
  Basalt restarts and the `reset_seq` it reports goes up (a new VIO frame;
  the navigation filter re-learns the heading offset and keeps its position).
* No output for 1.5 s while frames go in, or a speed above 80 m/s: VIO is
  reported `LOST` and restarted the same way.
* No `STATE` for 10 s while running: the Pi stops on its own.

## Runway recognition

The Pi learns the runway of this flight while it takes off from it and finds it
again in the picture on the way in. Nothing about the runway is set beforehand,
and nothing is laid out on it. The code (`pi/vio/src/runway_*`) has no
dependencies; the browser simulator runs the same files on rendered pictures.

**Learning.** On the take-off roll, in the climb and for the first 130 m flown
the odometry is still good to centimetres. Every metre or two one picture is
laid out as seen from above (0.25 m cells near the runway, 1 m further out).
In that map the runway is the band, about where the plane stood, that differs
in brightness from both sides and goes on along the take-off. Found from it:
direction, middle line, width, and the far end if it shows clearly. Its near
edge cannot be seen (the camera looks ahead), but it is where the tail wheel
stood. The flight computer gets all this once a second (`RUNWAY`). Passes over
the runway later in the flight add to the map; an end not seen at take-off may
be found then.

**Finding.** On the way in, from 130 m out, the outline is drawn as it would look
from where the plane believes it is, moved over the picture until it covers the
runway, and then fitted by least squares (position, height, attitude, width, far
end, brightness, contrast). The result is the plane's position with its
uncertainty (`FIX`). It is believed when the shape and the contrast agree, when
nothing else in the picture fits as well, when it agrees with what was known,
and, for the first one, when a second picture says the same.

**The newest picture only.** The recognition works on one picture; at most one
waits, and a newer one takes its place. What came in between is skipped, never
queued. Each result carries the time of its own picture and the flight
computer moves it on to now with the odometry. Basalt's own input queue is cut
from ten pictures to two for the same reason, the oldest making room.

**How many pictures a second.** Measured on full simulated flights (32 a row: 20 x 3 m
runway, wind 0–2 m/s, odometry scale 5 % and heading drift, picture noise,
0.2 s from picture to fix), navigation error at touchdown:

| Pictures a second (more than 60 m out / 60–20 m / closer) | along, 90 % / worst | across, 90 % / worst | |
|---|---|---|---|
| none | 12 / 18 m | 6.9 / 9.1 m | 19 of 24 short, all went round |
| 0.25 / 0.25 / 0.25 | 2.3 / 4.1 m | 2.3 / 4.3 m | |
| 0.5 / 0.5 / 0.5 | 1.3 / 2.6 m | 1.1 / 3.5 m | |
| 1 / 1 / 1 | 1.3 / 1.7 m | 1.0 / 1.9 m | the minimum |
| 2 / 2 / 2 | 1.4 / 5.6 m | 0.9 / 1.3 m | |
| 4 / 4 / 4 | 1.0 / 1.5 m | 0.9 / 1.4 m | |
| 8 / 8 / 8 | 0.9 / 1.0 m | 0.7 / 0.9 m | |
| 0 / 2 / 4 | 0.9 / 1.4 m | 1.3 / 2.4 m | 20 extra circuits: lined up too late |
| 2 / 0 / 4 | 3.0 / 6.6 m | 1.1 / 5.6 m | |
| 2 / 2 / 0 | 2.9 / 6.4 m | 1.8 / 2.2 m | |
| 0.5 / 1 / 4 | 1.0 / 1.4 m | 1.1 / 2.4 m | |
| 1 / 2 / 8 | 0.9 / 1.3 m | 0.7 / 1.3 m | |

So one good picture a second in **every** phase is the minimum, and no phase can
do without. The odometry carries the position between them, so more adds little:
the last pictures matter most because the runway is large in them. Default:
**1 / 2 / 4** (`runway_hz_far`, `_mid`, `_near`), which still leaves the minimum
when half the pictures fail (glare, blur). After the wheels touch no picture is
compared: from 0.6 m down the view along the ground says nothing, and the
odometry's speed controls the braking. The camera itself keeps running at 20 a
second for the odometry.

**Load.** One comparison takes 4–5 ms on a PC core (8–11 ms while the position is
still vague), learning a picture 2–3 ms. A Pi Zero 2 W core is about ten times
slower: **an estimate of 50 ms, to be measured on the Pi** (the program logs
the longest at the end of a flight). It runs behind the odometry's threads.

**Where it works.** Over pictures of paved, painted, concrete and mown runways, 2.5 to
16 m wide, nearly every picture from 100 m in was recognised, with 0.2–1.2 m of
error from 25 m in. **Limits:**

* The runway must differ in brightness from both sides (about 10 %). Plain grass
  cannot be recognised. Colour is not used: the camera's picture is grey here.
* The plane must start with its tail wheel on the edge. Started from further in,
  the landing aims at that spot, not at the edge.
* A far end that does not show clearly counts as unknown (short mown strips in patchy
  grass). The plane then lands the way it took off, whatever the wind.
* Everything here is from rendered pictures. Real light, shadows, blur and lens
  come with the first recorded flights: replay them before trusting it.

In the other phases of the flight the ground station does the recognition from the
live video ([ground-station.md](ground-station.md)).

## Still to do

* **Runway recognition on the Pi**: time per picture, and replays of recorded
  flights (above).
* **Hardware**: the Basalt backend compiles against Basalt's headers but has
  not run on the Pi; the blade-mask thresholds, exposure limits and clock
  caps need tuning on the real aircraft (phases 1–4 of the plan).
* **Covariance**: Basalt's own uncertainty is not read (it costs CPU); the
  Pi reports a drift model (0.3 m + 2 % of the path) as `pos_sd`.
