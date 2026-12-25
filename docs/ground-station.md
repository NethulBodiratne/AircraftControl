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
  WebAssembly, flying the v1 aircraft model inside the page. No Python needed:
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
* **navigation & link**: five lamps (position, camera VIO, radio link,
  ground station position, FTM ranging) and a small map of the estimate, its
  uncertainty, the dongle (or its candidate positions) and the latest radio
  range; **Details** opens the developer tab below
* command bar: mission, calibrate, **hold to arm**, disarm, photo, record
* camera view

**Developer mode** has one tab per sensor or subsystem. Each tab explains
what the sensor measures and its sign convention, and shows the values with
units and 30 s live charts:

* Overview, Attitude, Take-off & landing
* **Navigation & radio**: what the navigation knows and how well, at a
  glance. Status tiles, coloured green / amber / red, for position (VIO, dead
  reckoning or lost, with ± uncertainty), camera VIO (tracking, feature
  count bar, scale, heading offset, frame age), the Pi (running, CPU,
  temperature, lag), the radio link (tier with a signal meter marked at the
  weak and slim thresholds and the sensitivity, heartbeat loss, long-range
  mode, channel width 20/40 MHz and why), the **ground station position**
  (the dongle is found again every flight: "measuring ring" on the ground,
  "finding bearing" with a bar towards the 97 % lock, "MIRROR: TURN" when a
  straight leg leaves two places, "located" with its distance from the
  take-off point and ± uncertainty, how often
  it was checked, and beside it "checking" while a second search checks the
  lock, or "out of range" beyond FTM's reach), FTM ranging (the frame count and burst period chosen for the
  session, why, a progress bar through the running session, the last
  session's valid frames and spread), the range to the dongle (FTM, signal
  strength or "at least", with its age), and the airspeed source (pitot or
  the thrust–drag model). A map (centred on the take-off point) draws the
  latest range rings round the plane (FTM as lines, signal strength as
  bands, centred where the plane thought it was; how many, and whether to
  include rejected ones, in Settings: radio-link.md "Range rings"), the
  estimate's track, its uncertainty circle, the ground ring, the candidate
  dongle positions (dots sized by weight) until it is located, then the
  dongle with its uncertainty and the latest radio range as a ring round it,
  the home radius and the wind. A line runs from the plane to the dongle the
  whole flight with its bearing, distance and likely error (wedge), dashed
  while the dongle is still being found; a timeline shows the last 60 s of FTM sessions
  (running, used, failed; purple = 40 MHz, white = acquiring) above the link
  tier (long-range mode and 40 MHz marked); charts show the position and
  dongle uncertainty, the distance to the dongle (estimate against the radio
  range), the signal against the tier thresholds, VIO features and heartbeat
  loss. In the simulator the true track, the true dongle, the true distance
  and the true errors are drawn too. The Health list carries the same rows, and warnings sound for a Pi
  that stops answering, dead reckoning and a lost position.
* IMU, Altitude & barometer, Rangefinder, Airspeed, Battery, GPS & map,
  Camera & vision: picture, obstacles, the pictures the Pi and the ground station
  work on (the runway laid over it, the learned runway from above, the last answers),
  and at the bottom the **vision pipeline**: which processor does what and how the
  data flows between them, live. The Pi's own pictures show in the simulator only: on
  the real plane they stay on the Pi. Every step shows the time it takes and may
  take, and what holds the pipeline up is named above it ("Time limits and where
  work runs" below)
* Motor & ESC, Control surfaces, RC & manual input
* Settings → **Geofence**: the furthest distance from the take-off point
  and the furthest radio range from the dongle (0 = off); both are drawn on
  the navigation map in red. A caution sounds before take-off when the plane
  is more than 100 m from the ground station or the link is weak ("carry it
  back"): it would start without the dongle's ground ring.
* Health & faults (every fault flag), Events, Console (all serial
  commands), Parameters (read / set / save to flash), Link (message rates,
  damaged frames, log file), Settings

The ☀ button switches to a high-contrast theme for bright sunlight.

## Time limits and where work runs

**Time limits** (Camera & vision, vision pipeline). Each processor and link shows
"time of limit". Over it, or with pictures left out, it turns red, the steps
waiting for it amber, and the line above names both (kept for 3 s, to be readable).

| Step | Time shown | Limit |
|---|---|---|
| Motion tracking | exposure to position, longest in the last second (Pi, `lag_ms`) | 150 ms; also late when pictures are left out (`dropped`) |
| Runway recognition | one comparison (Pi, `look_ms`) | until the next picture is wanted: 500 / 250 / 125 ms on the way in |
| Video compression | exposure to compressed picture (Pi, `video_ms`) | 2/7 of the avoidance delay (100 ms) |
| Flight control | work in each control step (`cpu_pct`) | 5 ms |
| Serial link | computed from message size and `pi_baud` | the time to the next message |
| Between programs on the Pi | in memory, below 1 ms: not measured | the next picture |
| Video over Wi-Fi | how much later than the quickest picture of the last 30 s (the Pi's clock is not ours, so the fixed part of the delay is not in it) | 1/7 (50 ms) |
| Telemetry | longest gap between attitudes | 600 ms: beyond it a picture cannot be placed and is thrown away |
| Runway finder | adding a picture; the search | the next picture (0.3 s); the next search (4 s) |
| Obstacle detector | picture to answer | 6/7, all from the camera on (300 ms) |
| Avoidance planner | working out the escapes | 200 ms |
| Avoid command | simulator only | 1/7 (50 ms) |
| Live picture | decoding one picture | 50 ms |

The avoidance delay is the one the planner counts on (Settings, 0.35 s): if every
step keeps its share, the plan holds. In the simulator the Pi's times are
estimates; "The Pi is this many times slower" (Simulator panel) shows what a slow
one does.

**Where work runs on this computer** (`placer.js`). Nothing is assumed about the
computer. Each way to do a piece of work is timed on the real work, and the
quickest one at the moment gets the next job:

* just before a job a small fixed one is run on each processor; if it takes
  longer than it has at best, something else keeps that processor busy, and the
  time expected there goes up with it
* a processor our own work keeps busy for over 60 % of the time gets no more
  while another one is in time
* it changes only for a gain of 20 % or more, and times the others again now and
  then; one that fails is left alone for 30 s

| Work | Can run on |
|---|---|
| Runway search | a CPU core beside the page, or the GPU (WebGPU). Both give the same answer. Without either, the page itself in slices |
| Adding pictures to the ground map | the page (under 1 ms a picture; sending it elsewhere would cost more) |
| Live picture, H.264 | the video chip or the CPU (WebCodecs); changes at a key frame |
| Live picture, MJPEG | the browser decides and does not say |
| Obstacle detector | NPU (WebNN), GPU (WebGPU) or CPU. Each has its own worker and is timed before the flight, so that a slow or failing one never stops the others |

On the CPU the network uses several cores when the page comes from `gcs.py` (up to half
of them, at most 4), one on the hosted page. An NPU does neural networks only, so it is of use to the obstacle detector alone.

## Warnings

Taking off is a normal phase of flight: the countdown is an advisory (blue), and a
normal take-off raises no caution (checked in `tests/test_plan.js`).

Modelled on airliner alerting. Red **warnings** light MASTER WARNING, play a
repeating triple chime and a voice callout. Amber **cautions** light MASTER
CAUTION with a single chime. Click an annunciator to silence what is active
now; 🔔 mutes everything. The most important alert is also written large on
the flight display, and the airspeed tape has red (stall), amber (low) and
red (overspeed) bands. Thresholds are in Settings; the stall speed comes from
the weight & balance calculator.

| Alert | Level | Condition (airborne unless noted) | Callout / sound |
|---|---|---|---|
| STALL | warning | airspeed < 1.05 × stall speed (corrected for bank; 0.97 × on the approach, silent from the flare on), or LOW_ENERGY from the flight controller (no pitot) | "Stall, stall" + stick shaker |
| AIRSPEED LOW | caution | airspeed < 1.25 × stall speed (1.08 × on the approach, silent from the flare on) | "Airspeed low" |
| OVERSPEED | warning | airspeed > Vne | "Overspeed" + clacker |
| PULL UP | warning | sinking > 1.5 m/s with < 4 s to the ground (on the approach > 2.2 m/s and < 2 s) | whoop-whoop "Pull up" |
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
| OBSTACLE | warning / caution | an obstacle on the flight path: warning when no escape is left or under 5 s to impact, caution otherwise | "Obstacle. Climb." / "Obstacle. Turn left." |
| TELEMETRY LOST / weak | warning (armed) / caution | no data > 2 s / > 0.7 s | "Telemetry lost" |
| Flight-controller faults | warning / caution | IMU, upset, control lost, take-off abort, bad config / baro, rangefinder, airspeed, flight time, not level | spoken for warnings |
| EMERGENCY LANDING, IMU-failure glide | warning | phase | spoken |
| CONTROL LIMIT | caution | a surface at full travel for 2 s | chime |
| HIGH VIBRATION | caution | vertical accelerometer > 4 m/s² rms | chime |
| GPS LOST | caution | GPS data stopped | "GPS lost" |
| CPU busy | caution | flight computer > 80 % of each cycle | chime |
| Advisories | info | no pitot (limited stall warning), calibration running, you are flying, recording | — |

**Landings are judged as landings.** Low, slow and sinking is how a landing
should look, so speed, height and terrain alerts stay silent while the
approach is flown as planned and come back when it leaves that: slower than
the approach should be, sinking too fast, gear not down, a sensor failing.

Every alert is spoken with the browser's speech voice. Browsers only allow
sound after a click on the page; until then an advisory says so. **🔊 Test
alerts** plays a chime and a callout to check the speakers.

Also: "Take off" at the take-off roll, the cavalry-charge "Autopilot
disconnect" when manual control takes over, and "ten, five, three, two, one"
metre callouts on landing.

The flight controller never waits for the ground station. It has its own
battery thresholds and low-energy protection, and lands by itself when the
battery is critical.

## Checklist

**Developer → Checklist** (also the button beside ARM). One half the page checks
itself: battery, faults, calibration, sensors, compass, Pi, radio, runway length,
mission, plan and no-fly areas on the plane, geofence, and the weight: weigh the plane
ready to fly and enter it; more than 3 % from `mass_kg` is pointed out, and a button
sets the plane to it. The other half you tick by hand, afresh for every flight.

Open items do not block: holding ARM then names them and asks for a second hold
within 12 s. (The simulator does not ask.) The plane's own arming checks and the wait
for the Pi, rangefinder and link apply as before.

## Return and land, no-fly areas

See [no-fly.md](no-fly.md).

## Glide down and power saving

**Glide down** (command bar, or the console command `glide`) stops the motor
and makes the plane glide to a landing place, if one is in reach, or circle
down gently where it is ([takeoff-landing.md](takeoff-landing.md),
"Glide range"): pitch holds
`glide_speed_mps` when airspeed is known, otherwise `glide_pitch_deg`; it
flares with the rangefinder or barometer and disarms after touchdown. The
flight controller does the same by itself when it has no better option:
battery critical, barometer lost, flight time exceeded, a failed upset
recovery, or the ground station's link lost while you are flying manually
and not back within `link_wait_s` (30 s; see *Link lost while flying by
hand* below).
Without an RC receiver this is the last line of defence. `glide_failsafe 0`
restores the older powered descending orbit for those automatic cases.

**⚡ Power saving** (command bar, or `powersave on|off`, parameter
`power_save`) keeps the IMU and the 200 Hz control loop at full rate and
drops everything else to its minimum: barometer, rangefinder and airspeed
reads 10 Hz, battery 5 Hz, telemetry about 0.6 kB/s, ESP32 clock 160 MHz,
status LED off in flight. Without it the ESP32 flies at 160 MHz too and
moves to 240 MHz only while the loop needs it
([performance.md](performance.md)). In every mode
the CPU sleeps between control cycles: a hardware timer wakes the loop, so the
chip idles instead of spinning. A green ⚡ SAVING pill shows it is on. Graphs in
the ground station update more slowly. The motor dominates the power budget,
so expect a fraction of a watt; the camera computer (about 2 W) is the
bigger saving when vision is not needed.

Over Wi-Fi the plane sends its telemetry in batches, about ten UDP packets a
second, each holding every frame due in the last 100 ms; events and command
replies go at once. `wifi txauto on` on the console lowers the plane's
transmit power to 11 dBm while the ground station's signal is strong (above
−50 dBm for 5 s) and restores full power as soon as it drops below −60 dBm.
It is off by default because it trades link margin for battery. More in
[performance.md](performance.md).

**Best cruise speed** is a calibration item (Developer → Calibration):
with an airspeed sensor, the plane measures the power at five airspeeds and
sets the cruise speed for the longest range or the longest flight time. See
[inflight-calibration.md](inflight-calibration.md).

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

Manual flying is **stabilized** by default (`fbw_mode 1`: the roll stick asks
for a bank angle, the pitch stick for a climb or sink rate, centred sticks hold
wings level and altitude; see [takeoff-landing.md](takeoff-landing.md)); `fbw
direct` moves the surfaces straight from the sticks. Wi-Fi adds tens of
milliseconds of delay and drops out at the edge of its range (50–150 m), so
fly by hand close in. If an RC receiver is ever fitted, it always has
priority over the screen.

**FTM ranging reach while flying by hand.** The plane does not limit you,
but the warnings do: a caution "Near the edge of FTM ranging" past 80 % of
the reach the plane has measured this flight, and "OUT OF FTM RANGING REACH
— fly back toward the ground station" beyond it (ranging stops there, so the
position is no longer corrected). In autonomous flight it turns back by
itself, and after the climb it first searches for the ground station (phase
**SEARCH**, "Searching") before the mission; see
[radio-link.md](radio-link.md#searching-for-the-dongle-and-staying-within-ftm-reach).

**Link lost while flying by hand (LNKWAIT).** If the ground station's frames
stop for 1 s while you are flying, the plane does not land at once any more.
It climbs to at least `link_alt_m` (15 m), flies towards the take-off point
when its navigation knows where it is (VIO, dead reckoning with radio ranges,
or a rough radio-only position that is less uncertain than half the
distance), circles there, and waits up to `link_wait_s` (30 s). The phase is
**LNKWAIT**, with the warning "Link lost. Heading home." When the link
comes back you can take control again at once; otherwise, when the wait ends
with the link back, it holds the usual hand-off orbit and lands, and without
the link it glides down where it is. The same happens if the link drops
during the hand-off orbit just after you let go. A link that flickers at the
edge of its range does not restart the wait, and it is used once per
hand-flown stretch. While flying home it checks the radio range: if the range
grows for 15 s instead of shrinking, its position is wrong (one antenna
gives a distance, not a direction), so it stops homing and circles where it
is ("position doubtful"). `link_wait_s 0` restores the immediate landing.

## Simulator in the browser

`ground/web/static/sim/` contains the flight core compiled to WebAssembly
(`sim/wasm/build.sh`) and a six-degree-of-freedom model of the v1 aircraft
(2 m tail-dragger, 1.1 kg, folding mains, reverse thrust).
The aerodynamics are exported from the same JSBSim file the PC simulator uses
(`sim/wasm/export_aircraft.py`); the page also models propeller and motor,
battery, landing gear, servo lag, wind, turbulence and sensor noise. The
screen talks to it only through the telemetry protocol, exactly as it would
to the real plane.

The **🧪 Simulator** button opens the controls:

* time ×1 / ×2 / ×4, reset the plane to the runway, power-cycle the flight
  computer;
* the **field**: a new random one each session (it has a number: type it in to
  fly there again; **New random field** for another, or one after every
  flight), or a large park, farmland, the edge of a suburb, a lakeside, hill
  country, or the old simple one. They have trees, hedges, houses, barns,
  poles, fences, roads, ponds, crops and hills that the plane can fly into,
  roll over and see. The circuit side is kept flat and free of tall things;
* what the **runway** and the ground round it are made of, and wet or dry
  ([simulation.md](simulation.md) has the figures);
* wind, direction, turbulence;
* which sensors are fitted (pitot, rangefinder, GPS, ESC telemetry, camera
  with obstacle detector, the Pi running VIO, the ground dongle), the
  dongle's signal at 1 m and how far FTM works, **where the dongle really
  is** (north/east of the take-off point; the flight software is not told,
  it finds it every flight — 35 m south-west of the runway by default), ground
  reflections and FTM sessions taken off a reflection, the channel width
  setting (`radio_bw`) and how FTM does at 40 MHz;
* failures to inject: IMU, barometer, rangefinder, airspeed, GPS, motor, link,
  VIO losing tracking, the Pi stopping, the dongle unplugged (the plane stops
  hearing the ground station: manual frames stop, so flying by hand leads to
  LNKWAIT; the screen keeps receiving telemetry so you can watch it);
* a plane that differs from the model: mass, balance point, aileron/elevator
  effectiveness, warped wing, battery size, link delay;
* one-click scenarios: low battery, motor failure, gusty day, tail-heavy, weak
  controls + warped wing.

The dongle stands on a small control tower, 2 m tall with a radio dish. The
camera shows it, the obstacle detector reports it and the plane can hit it.
The runway recognition leaves it out (its direction in the skyline, the ground
under it in the map), so the way home still rests on the radio ranges, the
camera navigation and the runway itself (`tests/test_field.js` checks this with
the tower moved and with the same tower at another place).

The simulated Pi answers the flight computer the way the PC simulator's
does (`sim/vio_sim.py`): VIO in its own frame with a scale error and drift,
20 Hz, 60 ms late, starting after half a second of the take-off roll. The
radio link runs the firmware's own link-quality, FTM and channel-width code
(`sim/common/radio_sim.h`, shared with the PC simulator); the dongle's
access point is simulated too (answers, a 150–900 ms blip when it changes
width, and its own fall-back to 20 MHz).

When the XFLR5 data replaces the estimated aerodynamics in
`sim/jsbsim/aircraft/v1plane`, re-run `python3 sim/wasm/export_aircraft.py`
and both simulators fly it.

**Developer → Dead reckoning** (simulator only) compares the plane's own
navigation with simpler methods: see "Dead reckoning (no GPS)" below.

## Wi-Fi instead of a radio

The v1 builds use the ground dongle (below). Without one, build with
`-DGS_DONGLE=0` (other ESP32 boards: `TELEM_UART 2`): the plane
is then an access point **AircraftControl** (password `flyplane1`; change it with
`wifi ap NEWPASSWORD`). Connect the laptop to it, then in the ground station
choose *Listen on UDP 14560*. Or put both the plane and the laptop on a phone
or laptop hotspot with `wifi join SSID PASSWORD`. Type `wifi` on the USB
console to see the IP address, signal strength and whether the ground
station has been heard.

**Is Wi-Fi fast enough?** The full telemetry set is about 85 messages and
4.6 kB per second (37 kbit/s); the busiest are IMU and ATT at 50 Hz. Even a
weak Wi-Fi link moves over 1 Mbit/s, so telemetry uses only a few percent of
it. Video is what fills the link: 640×360 MJPEG at 30 fps is roughly
4–8 Mbit/s, H.264 about a third to a fifth of that (see Camera). When the
signal gets weak, video frames arrive late or are dropped first; to keep the
telemetry fresh, the camera should use its own link or a lower frame rate. Telemetry is sent as UDP, so a lost packet is
simply replaced by the next one 20–100 ms later (no stale data piles up).
Commands are different: each carries an id (`#17 arm yes`) and the ground
station re-sends it every 0.8 s until the aircraft's `ACK` arrives (4 tries,
then a warning). The aircraft executes an id only once, so a re-send after a
lost ACK is harmless. Try it with *Packet loss* in the simulator panel.

**Ground dongle.** With `GS_DONGLE 1` (the default on the v1 boards) the plane joins a second ESP32-S3
plugged into the laptop instead (firmware/Dongle, powered by the laptop):
the ground station opens its serial port like a USB link. The plane then
grades the link (good, weak, slim, lost), drops to a slim telemetry set and
long-range mode near the edge, and measures its distance to the dongle (FTM)
for the navigation. The *Link* screen shows the tier, signal, the FTM
setting the plane chose and why, and the last range; the *Health* list shows
the tier. See [radio-link.md](radio-link.md).

**Bluetooth?** It does not help: its range is shorter than Wi-Fi's, and on
the ESP32 it shares the same 2.4 GHz radio and antenna, so running both slows
Wi-Fi down. For more range, use a better antenna, or ESP-NOW long-range mode
with a second ESP32 plugged into the laptop, or the 433/915 MHz SiK radio
(`TELEM_UART 1`) for telemetry with Wi-Fi only for video.

Range is the limit: with the ESP32's small PCB antenna, expect roughly
50–150 m in the open. More with an external antenna (the XIAO ESP32-S3 has a
connector) or a field router with good antennas on the ground side. Beyond
the link range the plane carries on with its mission, and manual control
hands back to the autopilot.

## Camera

The v1 camera is a **Raspberry Pi Camera Module 3 Wide** on a **Pi Zero 2 W**,
powered through the flight controller's Pi switch (D2). The Pi program
(`pi/vio`, [vio.md](vio.md)) owns the camera: it runs VIO on a small grey
image and records the flight video through the Pi's hardware H.264 encoder.
Only one program can use the camera, so the live picture comes from the
same program, not from a second camera server on the Pi.

**Live video from the Pi program.** With `live = 1` in
`/etc/aircraft-vio.conf` the Pi pushes its video to `live_host:live_port`
(this computer, port 5600) while the camera runs (from arming to disarm).
Two choices on the Pi, so they can be compared in the field:

| `live_codec` / `live_transport` | Bandwidth (640×360, 15–20 fps) | On a weak link | Pi cost |
|---|---|---|---|
| `h264` / `udp` (default) | ~0.8–1.5 Mbit/s | frames drop, delay stays low; after a lost frame the picture waits for the next key frame (`live_key_s`, 1 s) | none extra: the recording's own encoder output |
| `h264` / `tcp` | same | nothing lost, but frames queue and the picture lags; the Pi drops whole frames when its send queue (256 kB) is full | same |
| `mjpeg` / `udp` | ~2–8 Mbit/s (`live_jpeg_quality`, `live_fps`) | each lost frame costs only itself | the hardware JPEG encoder, a copy of each sent frame |
| `mjpeg` / `tcp` | same | as H.264/TCP | same |

H.264 shares the recording's size and bit rate (`video_width`,
`video_height`, `video_kbps`): for a live link, 640×360 at about 1500 kbit/s
is a good start, at the cost of a smaller recording. The ground station
listens for both transports on the same port and shows under the picture
what is arriving: codec, transport, kbit/s, frames per second, frames lost
and jitter (how unevenly frames arrive compared with when the Pi took them).
H.264 is decoded in the browser (WebCodecs: Chrome, Edge, Safari 16.4+).
The packet format is in `pi/vio/src/live.h`.

1. Put the Pi on its **own** network or a phone hotspot, not on the plane's
   access point: with the plane as the access point, every video frame would
   be relayed through the ESP32 and crowd out telemetry and manual control.
2. On the Pi, set `live = 1`, `live_host` to this computer's address and the
   codec and transport to try. On this computer, allow UDP and TCP port 5600
   through the firewall.
3. In **Developer → Settings**, set *Camera source* to *Pi program live
   video* (and the port if you changed it).
4. **Developer → Camera → Start camera.** The picture appears once the Pi
   is armed (an H.264 picture at the next key frame).

**MJPEG from a URL.** An ESP32-CAM or XIAO ESP32-S3 Sense running the
Arduino *CameraWebServer* example (stream at
`http://<camera-ip>:81/stream`), or `picamera2`'s `mjpeg_server` on a Pi
that is not running the Pi program: set *Camera source* to *MJPEG stream from
a URL* and enter the stream URL (and optionally a photo URL).

The ground station holds the only connection to the camera and shares it with
every screen and the recorder:

* **Photo** saves the camera's full-resolution still to `ground/media/` (the
  photo URL), or the current video frame (from H.264 it is decoded by
  ffmpeg).
* **Record** saves the stream as it arrives (`.mjpeg` or `.h264`). When
  ffmpeg is installed it becomes an MP4 when you stop: H.264 is only
  re-boxed (no re-encoding), MJPEG is converted. Without ffmpeg VLC plays
  both files.

### Camera requirements for vision

For detection from a moving plane the camera matters more than the model:

| Requirement | Why | ESP32-CAM (OV2640) |
|---|---|---|
| Global shutter | a rolling shutter bends trees and the horizon in turns and vibration | rolling shutter |
| 60+ fps | less blur, newer frames, more frames to confirm a detection | ~10–25 fps at VGA |
| High dynamic range | bright sky and dark trees in one frame | limited |
| 80–120° horizontal field of view | sees obstacles in turns and across the climb | lens dependent |

Global-shutter sensors that fit: Sony **IMX296** (1.6 MP, 1440×1080 at
60 fps, the Raspberry Pi Global Shutter Camera), onsemi **AR0234** (2.3 MP,
1920×1200, up to 120 fps on the sensor; modules typically 60 fps at 1080p),
and OmniVision **OV9782** (1 MP colour, 1280×800 at 120 fps). All of them
are MIPI CSI cameras, which the ESP32-S3 cannot read, so they need a small
companion computer (a Raspberry Pi Zero 2 W or similar). That computer can
also do the JPEG/H.264 encoding and send the video on its own Wi-Fi, leaving
the flight controller's link alone. Global-shutter sensors usually have less
dynamic range than the best rolling-shutter ones; check the datasheet's dB
figure and prefer a module whose ISP has auto-exposure tuned for outdoors.

### Vision delay and input resolution

Detection time grows roughly with the number of input pixels, so a smaller
model input is the cheapest way to cut delay:

| Model input | Pixels | Relative detector time | A 4 m tree at 100 m (90° lens) |
|---|---|---|---|
| 640×384 | 246 k | 1.0 | 16 px wide |
| 640×360 | 230 k | 0.94 | 16 px |
| 512×288 | 147 k | 0.6 | 13 px |
| 320×180 | 58 k | 0.23 | 8 px — too small to detect reliably |

512×288 to 640×384 is the right range: detectors need roughly 10–16 pixels
across an object, and at 12–15 m/s a 100 m detection range gives 7–8 s of
warning. Sending the smaller image also cuts the Wi-Fi time. A realistic
budget is: exposure and read-out ~17 ms (60 fps), encode ~10 ms, Wi-Fi
20–60 ms, detection 5–15 ms on a laptop GPU or 30–80 ms on its CPU, command
back 10–30 ms: **~0.1–0.2 s** in total, about 2–3 m of flight. The avoidance
planner assumes 0.35 s (Settings → *planner latency*) to keep a margin.

### Obstacle avoidance

Obstacles come from the neural network on this computer
([obstacle-detection.md](obstacle-detection.md); Settings -> *Obstacle detector*), or
from another program as `OBS` messages (class, bearing, elevation, top, width, distance). They are
turned into an avoidance plan on the ground station (`static/planner.js`),
shown under **Camera → Obstacles & avoidance**:

* the obstacle's position relative to the plane, and the **time to impact**
  at the current speed;
* whether it is on the flight path at all (lateral and vertical margins);
* three escapes — **climb**, **turn left**, **turn right** — each simulated
  forward with the plane's own limits: link and vision delay, roll rate,
  maximum bank, climb rate (settings *plan_\**). An escape is only offered
  if it clears this obstacle *and every other one detected*; the time margin
  says how many seconds are left before that escape stops working;
* what happens **after** each turn: the firmware flies an avoidance for
  `avoid_time_s` and then goes back to its route, so the planner rolls the
  plane back to the autopilot's own bank (its roll setpoint, `ATT.roll_sp`,
  as it was before the command) and checks that the route does not carry it
  straight back into the obstacle. An escape that only postpones the hit
  ranks below one that does not, whatever its margin now;
* a top view and a side view of the obstacle, the plane and the escapes.

Choosing between two turns that are about as good (within 0.3 s): a plane
already banked keeps turning the same way (no roll reversal); a level plane
turns away from the side the obstacle is on. The callout then holds its
direction: it changes only when the other turn becomes clearly better, so it
does not flip between "left" and "right" every few tenths of a second. While
an avoidance sent from this screen is being flown, the callout names that
turn as long as it still clears, instead of telling the pilot to reverse
halfway through it.

With **Auto** ticked, the ground station sends the best escape by itself when
its margin falls below 2 s; otherwise the pilot clicks *Climb* / *Left* /
*Right*. The flight controller accepts `avoid climb|left|right|off` only when
it is armed, airborne, not under manual control, and in climb, cruise, orbit
or tune. It then climbs `avoid_climb_m` (10 m) at up to `avoid_climb_mps`, or
turns `avoid_turn_deg` (45°) at `avoid_bank_deg` (35°), holds it for
`avoid_time_s` (8 s) and goes back to its mission. A warning "OBSTACLE —
climb/turn" is spoken when an escape is needed soon or none is left.

The browser simulator places trees and buildings around the field (shown in
the simulated camera and on the truth map) and has a scenario *tree on the
climb-out*: without avoidance the plane hits it, with Auto it climbs or turns
round it (this is checked in `tests/test_browser_sim.js`). The same test
flies both turns for real for four trees — just right and just left of the
climb-out, inside and outside the right-hand crosswind turn — and checks the
planner picks the turn that clears by more (or one within 1.5 m of it).

Because the decision is made on the ground, it stops working when the link
drops; the flight controller's own failsafes stay in charge. Distance sensors
(a ToF array or a small lidar) are a good second source, because a single
camera only estimates distance from the object's size.

## Dead reckoning (no GPS)

**Developer → Dead reckoning** (simulator only) compares position estimates
with the true position. The solid lines are the plane's real navigation:
three copies of the flight core's `NavFilter`, fed the plane's own
measurements (they run only in flight, so Start pressed on the ground waits
for lift-off; `fc_shadow_*` in `sim/wasm/wasm_api.cpp`), so they cannot drift
from the flight code. The dashed lines are simpler methods
(`ground/web/static/sim/deadreckon.js`). Error at landing over 40 simulated
flights (wind 0–4 m/s, compass calibrated, started 15 s after lift-off):

| Method | median | 90 % |
|---|---|---|
| **Current system (no pitot)** | 2 m | 5 m |
| **Current system + pitot** | 3 m | 6 m |
| **Current system, camera navigation lost at the start** | 11 m | 28 m |
| Airspeed + heading + dongle signal strength | 57 m | 169 m |
| Airspeed + magnetometer heading | 163 m | 272 m |
| IMU + magnetometer (9-DOF filter) | 1.2 km | 1.8 km |
| IMU only (6-DOF) | 1.9 km | 2.9 km |

(These flights had a pitot on board; the copies started from the same state.)
The current system uses the main IMU, boom compass, camera navigation (VIO),
FTM, the dongle's signal strength, the barometer, and the throttle with the
thrust–drag model (estimated until the XFLR5 data is in; drag is learned in
steady level flight). The backup IMU and compass take over on a failure. A
pitot corrects the airspeed model; it does not replace it.

The magnetometer keeps the *attitude* right (no gravity leaking into the
horizontal acceleration), which helps a lot, but accelerometer bias still
integrates twice. The big step is to stop integrating acceleration: an
airspeed sensor plus a magnetometer heading gives velocity directly, and
its error is mostly the unknown wind. Wi-Fi signal strength (RSSI) is a poor
ruler — about ±5 dB, i.e. ±40 % in distance — but it does not drift, so it
stops the error from growing and lets the filter estimate the wind. The
ground station's own link RSSI comes with every packet. Nearby networks are
not used (radio-link.md, "Other Wi-Fi networks"). The magnetometer needs a
hard-iron calibration in the plane and is disturbed by motor current (both
are simulated). GPS remains the right answer for real navigation.

## The original runway

For consecutive flights without carrying the plane back. The plane starts
every flight cold and calls the point where it is armed (0, 0), so each
landing would shift the next flight. The ground station remembers the runway
of the session's first take-off (*Developer → Navigation & radio → Original
runway*; "Take it afresh" replaces it) and finds it again:

| When | How | Says |
|---|---|---|
| standing, before take-off | the skyline in the camera picture against the one kept | on the original runway / not / unsure; unknown without video |
| dongle located | the runway's place relative to the dongle | "from the dongle only" (typically 5–15 m) |
| in flight | the last 36 s of video laid out as seen from above, matched with the same view kept from earlier flights | "found in the video" |
| no match, but a straight strip near the expected place | moved sideways onto it | always needs the pilot |

The map is centred on this flight's take-off point and shows the original
runway at its true place once that is known, not before (fainter while it is
known from the dongle only).

Settings: **Landing place** (this flight's take-off point, the default, or the
original runway; sent to the plane as `land_at` while it is disarmed), **Ask
before landing on the original runway** (on by default; when off, only a runway
recognised in the video is landed on unasked), **Look for the original runway
in the video**, **Camera picture delay**. While it waits for the runway or for
your answer the plane circles; a low battery or the flight-time limit
(`max_flight_s`) lands it at this flight's take-off point.

It needs a **calibrated compass** (uncalibrated, the heading was 9° off by the
third simulated flight and nothing matched) and live video from the Pi
(`live = 1`). Without video you get the dongle's estimate and are asked.

Simulator (`tests/test_runway.js`, 12 days of five flights, painted and plain
grass runways, wind 2 m/s): runway shown 4–8 m off (median of a day), 90 %
within 5–12 m; stops 0–14 m beside the original centre line. Standing within
5 m: never "not on it"; at 30–50 m: "not" or "unsure".

## Maps and graphs

Every map zooms: mouse wheel, pinch, double click or the + and − buttons; drag
to move it, **Fit** to follow the plane again.

Under every graph stand the lowest and highest value of each line in the flight,
from arming to disarming. ‹ and › step through the earlier flights of this
session (up to 50; they are gone when the page is closed, the logs are not).

On the navigation map the orange dashed line is how far the plane could glide
straight ahead in each direction right now, wind included; the solid orange line
the path it would fly to its landing place. The **Glide range** card has the
numbers.

## Files

```
ground/gcs.py            program: links, logging, camera, WebSocket server
ground/protocol.py       telemetry encoder/decoder (matches the firmware)
ground/web/index.html    the screen
ground/web/static/       app.js (screen logic), runway.js (runway recognition), runwaywork.js + runwayworker.js (its search, on another core or the GPU), placer.js (which processor), visionpanel.js (vision pipeline), mapview.js (map zoom), glidepanel.js (glide range), sim/ (demo plane), style.css
ground/logs/             telemetry logs (*.tlm), CSV exports
ground/media/            photos and videos
ground/settings.json     your settings (battery, motor/prop, camera URLs)
```
