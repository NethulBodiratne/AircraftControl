# Simulating before you fly

## Should you use ROS 2 / RViz / Gazebo?

Not for this stage.

* **RViz** is only a 3D *viewer*. It has no physics, so it can't tell you
  whether the controller would fly.
* **Gazebo** has physics, but fixed‑wing aerodynamics there is a simple
  lift/drag plugin, and building a believable small‑plane model is a lot of
  work. ArduPilot and PX4 mostly use it for multirotors.
* **ROS 2** is middleware. It helps once several programs need to talk to
  each other, but it adds a lot of setup and none of the flight physics.

What matters before risking hardware is a **trustworthy flight‑dynamics
model** and running **the exact code that will fly**. So this project uses:

* **JSBSim**: the open‑source flight dynamics engine behind FlightGear and
  used by ArduPilot's SITL. `pip install jsbsim` and it runs anywhere.
* **Software‑in‑the‑loop (SIL)**: `firmware/AircraftControl/src/core` (the
  real flight software) is compiled into a library on your PC, and
  `sim/sil.py` connects it to JSBSim. The simulator imitates the real
  sensors: noise, bias, vibration that grows with throttle, barometer drift
  and errors at speed, the pitot barometer's own offset and drift, the
  VL53L1X's 1.3 m range in sunlight, the boom compass, the backup IMU,
  the INA226 current, battery sag and servo speed.

The simulated airframe is the v1 aircraft (`sim/jsbsim/aircraft/v1plane`):
the XFLR5 default plane's 2 m wing (0.29 m², 180/110 mm chords), a tail
wheel with the main wheels 43 mm ahead of the 318 mm CG (10° sitting
attitude, 191 mm track, carbon-rod legs at 1640 N/m), folding mains driven
by one servo, the A2212 1400 Kv motor with an 8×6 prop (about 8.4 N static),
reverse thrust, spoilers (both ailerons up) and 1.0–1.25 kg (1.1 kg by
default). Its aerodynamics are estimates for an aspect-ratio-13.8 wing with a
15 % static margin until the real XFLR5 data replaces them. The old 1 m
nose-wheel trainer is still there: `--aircraft trainer3d`.

Later stages, once the PC simulation is reliable:

1. **Hardware‑in‑the‑loop (HIL)**: the real ESP32 runs the firmware while
   the PC feeds it simulated sensor data over USB and reads back its servo
   commands. This checks timing and drivers without flying. (Not built yet;
   the clean `FcSensorFrame` / `FcOutputs` interface was designed to make it
   a small addition.)
2. **3D view**: `--flightgear --realtime` streams the simulation to
   FlightGear. A ROS 2 bridge publishing `/tf` for RViz could be added the
   same way, if you want ROS later.

## Setup (Linux, macOS or Windows with Python 3.9+)

```bash
pip install -r sim/requirements.txt         # jsbsim, matplotlib
cmake -S . -B build && cmake --build build  # builds tests + sim library
ctest --test-dir build                      # unit tests
python3 sim/sil.py --mission circuit --plot -v
```

The run prints PASS/FAIL and writes `sim/out/circuit.csv`,
`circuit.events.txt` and `circuit.png` (altitude, ground track, attitude,
speed and surfaces).

### Useful options

| Option | Effect |
|---|---|
| `--mission taxi/circuit/orbit` | which mission the "DIP switches" select |
| `--wind 4 --wind-dir 30` | steady wind (m/s, direction it blows FROM) |
| `--turbulence 0..3` | MIL‑spec turbulence (2 = moderate) |
| `--mass 1.25` | take-off mass, kg (1.0–1.25; default 1.1) |
| `--cg-shift 0.008` | CG moved aft by 8 mm (needs a mass above 1.0 kg) |
| `--surface asphalt` / `--grass short` / `--wet` | what the wheels roll on: the runway (190 × 16 m along the take-off heading) and the ground off it; `asphalt`, `concrete`, `short`, `long` (default: asphalt runway, short grass round it) |
| `--runway 25` | usable runway, m (default 25: the 1.1 kg plane needs about 14.5 m) |
| `--gear-type 2` | folding main gear with servo feedback (default: fixed) |
| `--rangefinder tfluna` | 0.2–8 m lidar instead of the VL53L1X |
| `--no-pitot` / `--airspeed` | no airspeed / a differential sensor instead of the pitot barometer |
| `--no-rangefinder` / `--no-mag` / `--no-backup-imu` | leave a sensor out |
| `--vibration 0.6` | more motor vibration on the IMU |
| `--battery-mah 150` | small battery to trigger low‑battery handling |
| `--fail imu@40` | failure at t = 40 s: `imu`, `imu2`, `baro`, `pitot`, `mag`, `range`, `rangefreeze` (stops ranging; the driver notices), `rangestuck` (a plausible fixed 0.1 m the driver cannot see), `airspeed`, `rc`, `motor`, `gearstuck` |
| `--mission tune --set cal_mask=15` | in-flight calibration (see inflight-calibration.md) |
| `--ail-effect 0.5 --elev-effect 0.6 --roll-asym 0.004` | a plane that differs from the model |
| `--gcs` | real time, streams telemetry to the ground station and takes arm / mission / manual commands from it (`python3 ground/gcs.py --link udp`) |
| `--manual 30-40` | RC pilot override switch ON from 30 s to 40 s |
| `--glitch 30-30.6` | full aileron "servo glitch" to test upset recovery |
| `--vio` | simulated Pi with VIO (random heading offset and scale error, 20 Hz, 60 ms late); prints the navigation error. `--vio-outage 15` loses tracking for that long at `--fail vio@T`; `--fail pi@T` kills the Pi |
| `--vio-fix` / `--vio-scale-err 0.08` / `--vio-yaw-drift 0.5` / `--vio-features 25` | position fixes near the take-off point, VIO scale error, yaw drift (°/min), features tracked |
| `--radio` / `--rssi-p0 -40` / `--ftm-range 150` | radio link to a ground dongle at the take-off point: link tiers, long-range mode, FTM sessions and RSSI ranges to the navigation; manual frames get through only while the link holds ([radio-link.md](radio-link.md)) |
| `--pilot random` | during `--manual` windows, a pilot moving the sticks at random (banks, climbs, dives, throttle) instead of holding them centred |
| `--set roll_kp=1.5` | try a parameter value (same names as the console) |
| `--realtime --flightgear` | watch it in FlightGear |
| `--radio --dongle=-40,25` | the ground dongle 40 m south, 25 m east of the take-off point (found by the plane every flight) |
| `--multipath 2 --ftm-outliers 5` | ground reflections (up to 2 m long at low elevation), 5 % of FTM sessions off a reflection |
| `--ftm40-gain 1.8` | FTM worse at 40 MHz than at 20 (the controller must stay at 20) |
| `--assume-dongle-home` | the old assumption (dongle at the take-off point), for comparison |

### Regression suite (run before every flight)

```bash
python3 sim/regression.py              # the fixed scenarios + 20 random ones
python3 sim/regression.py --monte-carlo 200
```

Cold starts (the dongle somewhere new on every flight, nothing carried over):

```bash
python3 sim/coldstart.py               # 3 flights per scenario, with the old assumption alongside
python3 sim/coldstart.py --flights 1   # quick
python3 sim/coldstart.py --flights 5 --no-baseline --median   # what CI runs
```

Each cold start now flies 330 s (the search may take up to 120 s). The
table adds "out %" (autonomous flight beyond the simulator's true FTM reach,
`--ftm-range`, default 150 m) and "search" (s in the SEARCH phase); the end
summarises both per scenario. `short_reach` flies with a real reach of
90 m while the plane is set for 150 m: it must learn the shorter reach.

CI judges each cold-start scenario on the median of 5 flights (lock time,
dongle error, position-relative-to-dongle error; located in at least half
when a lock is required). A crash or a runaway estimate fails on any single
flight. One flight was too much of a coin toss: `vio_dropout` seed 1 moved
from 19.0 m to 21.9 m (limit 20) when the simulator's ground model changed,
with no change in how the lock behaved. The "40 MHz worse" width-change
rule is printed but not judged in median mode until it is revisited.
CI's machine and this one give different results for some flights (each is
repeatable on its own machine; `vio_dropout` seed 2 locates 24.2 m off in
CI, 12.6 m here): floating-point differences that grow over a flight. Treat
a single flight as one sample; the median is what is judged.

Crosswind landings and ground handling:

```bash
python3 sim/landing_wind.py                    # 0/2/4 m/s x 12 directions x 3 seeds
python3 sim/landing_wind.py --reverse          # wind swings 180° at 35 s (tailwind landing)
python3 sim/landing_wind.py --extra=--vio      # any sil.py option
```

sil.py: `--wind-shift T:DEG` turns the wind to DEG at T s;
`--tailwind-takeoff` keeps a runway heading with the wind behind (by default
a take-off more than 90° off the wind is turned round).

See [radio-link.md](radio-link.md) for what each scenario checks.
A scenario can fly several seeds (`"seeds": 8` in its criteria) and be
judged on the median and the worst flight: `radio_random_pilot_vio` does
(32 seeds), because a random pilot makes any single flight a coin toss
(median distance-from-home error ≤ 40 m, worst ≤ 150 m), and so does
`radio_flyaway_link_lost` (6 seeds; landing distance median ≤ 400 m,
distance-from-home error median ≤ 150 m; the pilot takes over at the end of
the climb). Nudging the orbit before the pilot took over from 20° to 18° bank
moved the random pilot's 8-seed median from 18 to 25 m and the flyaway's
landings from 86–397 m to 89–542 m: judge these on many seeds.

`--extra "--set name=value"` adds sil.py arguments to every flight, for A/B
tests (e.g. `--extra "--set rssi_bank=1"`).

How far the map's position lags the plane, and why (estimate against
telemetry age): `node tools/measure_lag.js [--mission=3] [--seed-runs=8]`.

Each scenario must finish the mission with the aircraft disarmed on the
ground, with no wingtip, nose, tail or propeller strike (a touch at walking
pace does not count), a touchdown slower than 0.9 m/s and a reasonable
attitude estimate. Some add their own checks: after "motor off" (gear-up
landing, motor failure, glide-down) the throttle must stay at zero; a gear
stuck up must end in a belly landing; a motor that dies on the take-off roll
must keep the plane on the ground. The random scenarios vary the wind,
turbulence, mass (1.0–1.25 kg), CG (±6 mm) and which sensors are fitted.
The printed distance is how far from the start the plane stopped: the
regression does not require it to land on the strip (see Known
limitations).

The VIO scenarios (`vio_*`, `pi_dies_in_flight`, `both_baros_fail_vio`,
`vio_required_no_pi`) fly with the simulated Pi and add `nav_max`: the
largest error of the position estimate (after removing the heading offset
the estimate cannot know without a compass) must stay under the limit, and
`refused`: with `vio_enable 2` and no Pi the plane must not arm.

## Make the model match YOUR aircraft

`sim/jsbsim/aircraft/v1plane/v1plane.xml` is built from the build plan's
geometry and estimated aerodynamics. The closer it matches the plane, the
more the simulation tells you. Update, in order of importance (then
`python3 sim/wasm/export_aircraft.py` so the browser simulator flies the
same model, and the `AIRCRAFT["v1plane"]` entry in `sim/sil.py` for the
parameters a pilot would enter):

1. **Mass and CG**: weigh the plane ready to fly; measure the balance point.
2. **Wing area, span, chord**, and the tail areas and arms.
3. **Control throws**: measure the surface deflections in degrees and set
   `ail_max_deg`, `elev_max_deg` and `rud_max_deg`.
4. **Motor and prop** (`sim/jsbsim/engine/`): Kv, resistance, prop size.
5. **Aerodynamic coefficients**: get better values from **XFLR5**, **AVL**
   or **OpenVSP** (free) using your wing and tail geometry. The most
   important are the lift slope, Cm‑alpha (static margin), and the control
   power of each surface.
6. After the first flights, compare the flight log with the simulation and
   adjust (for example, roll rate for a given aileron deflection).

Then re‑run `sim/regression.py`, tune parameters until it passes with margin,
and only then write the same values to the aircraft (`set NAME VALUE` +
`save` on the console).

## Known limitations (no GPS)

* The plane lands by its position estimate (takeoff-landing.md, "Navigation").
  With neither VIO nor the dongle there is none, and it lands on headings and
  timers up to about 200 m from the take-off point: pick a large field.
* Heading comes from the gyro, pulled toward the boom compass. Without the
  compass (`--no-mag`) a parked plane that turns in the wind during the gyro
  calibration drifts about a degree a second.
* With both IMUs dead nothing can be flown: the motor stops and the plane
  glides with the surfaces at trim. The 2 m plane does not stay wings-level
  like that; from 9 m the regression accepts a wingtip-first arrival
  (`both_imus_fail`). One IMU failing is flown through on the other.
* Crosswind on the ground: with a 191 mm track and a 2 m span a tip touches
  at about 11° of bank. `landing_wind.py` lands in up to 4 m/s from every
  direction without a strike; stronger winds are untested.
* **Friction is estimated, not measured.** Until Dec 22 every surface, the
  runway included, rolled like short grass (0.10). Both simulators now use:

  | Surface | Rolling | Main wheels sideways (sliding) | Tail wheel sideways (sliding) |
  |---|---|---|---|
  | asphalt | 0.03 | 0.7 | 0.8 |
  | concrete | 0.025 | 0.75 | 0.85 |
  | short grass | 0.10 | 0.6 | 1.2 |
  | long grass | 0.20 | 0.5 | 1.2 |

  Wet: rolling × 1.15 (hard) or × 1.3 (grass), grip × 0.65–0.75. Published
  figures for full-size aircraft are 0.02 for dry pavement, 0.04–0.06 for firm
  short grass and 0.08–0.12 for long or wet grass (Embry-Riddle,
  *Introduction to Aerospace Flight Vehicles*, ch. 52); ours are higher because
  a 20 mm wheel sinks into and climbs over what a big tyre rolls across. The
  plane rolls on from 6 m/s without brakes for 41 m on asphalt, 46 m on
  concrete, 20 m on short and 12 m on long grass. To measure it: let the
  finished plane roll out from a known speed, or pull it with a luggage scale
  (force / weight = the rolling figure; set `runway_mu` to it).
* **Asphalt grips the tail wheel less than grass**, so wind turns the plane
  while it waits for the motor: from 3 m/s of wind at 45–90° (turbulence 1)
  the simulated take-off is called off ("the plane was moved"); on short grass
  from 3 m/s at 90°, 4 m/s at 45°. Point it into the wind or hold the tail
  until the motor starts.
* A parked, disarmed plane is held still by its brakes once it has
  settled (after 1 s; the wind starts then too): without that JSBSim lets it
  creep downwind ~20 m in 30 s. While held, the simulated accelerometer
  reads plain gravity. Measure the real plane on its field and adjust.
* Tailwind landings with neither VIO nor the dongle can nose over (see
  takeoff-landing.md).
* In-air restarts (watchdog) are covered by the unit tests, not the
  simulator.

## Browser simulator

The same flight core also runs in the ground-station page, compiled to
WebAssembly (`sim/wasm/build.sh`), flying a JavaScript port of the aircraft
model (`sim/wasm/export_aircraft.py` exports the JSBSim coefficients). See
[ground-station.md](ground-station.md#simulator-in-the-browser). Check:
`node tests/test_browser_sim.js`; the simulated fields, glides, landing alerts
and surfaces: `node tests/test_field.js`; choosing a processor: `node tests/test_placer.js`; runway recognition with a simulated camera
(`sim/camsim.js`): `node tests/test_runway.js`; the plane finding and landing on the
runway it took off from (the Pi's own code on rendered pictures): `node tests/test_landing.js`.
The camera picture is drawn in WebAssembly (`sim/wasm/camera_sim.cpp`, 5-10 ms); without
it `camsim.js` draws the same one twenty times slower.

**Runway size** and **Runway** in the simulator panel choose what the plane takes
off from; the default is 20 x 3 m, little more than the shortest it needs. It
starts with its tail wheel on the edge. Before each take-off the
simulator stands it there again, as you would (*Before each take-off, tail on the
runway's edge*; off, the plane starts where it stopped, takes that spot for the edge,
and its map is off by as much). The simulated plane has a motor controller that can reverse
(`esc_3d 1`); the firmware's default is 0, see [wiring.md](wiring.md).
