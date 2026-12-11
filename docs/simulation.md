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
  and errors at speed, rangefinder limits, battery sag and servo speed.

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
| `--airspeed` / `--no-rangefinder` | fit or remove optional sensors |
| `--vibration 0.6` | more motor vibration on the IMU |
| `--battery-mah 150` | small battery to trigger low‑battery handling |
| `--fail imu@40` (`baro`, `range`, `airspeed`, `rc`) | sensor dies at t = 40 s |
| `--mission tune --set cal_mask=15` | in-flight calibration (see inflight-calibration.md) |
| `--ail-effect 0.5 --elev-effect 0.6 --roll-asym 0.004` | a plane that differs from the model |
| `--gcs` | real time, streams telemetry to the ground station and takes arm / mission / manual commands from it (`python3 ground/gcs.py --link udp`) |
| `--manual 30-40` | RC pilot override switch ON from 30 s to 40 s |
| `--glitch 30-30.6` | full aileron "servo glitch" to test upset recovery |
| `--set roll_kp=1.5` | try a parameter value (same names as the console) |
| `--realtime --flightgear` | watch it in FlightGear |

### Regression suite (run before every flight)

```bash
python3 sim/regression.py              # 16 fixed scenarios + 20 random ones
python3 sim/regression.py --monte-carlo 200
```

Each scenario must finish the mission with the aircraft disarmed on the
ground, with no wingtip, nose or tail strike, a touchdown slower than 2 m/s
and a reasonable attitude estimate.

## Make the model match YOUR aircraft

`sim/jsbsim/aircraft/trainer3d/trainer3d.xml` is a generic 1 m, 850 g
trainer. The closer it matches your plane, the more the simulation tells you.
Update, in order of importance:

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

* Position is unknown, so in wind the plane lands some distance from the
  take‑off point. The regression output shows the distance for each
  scenario; expect tens to a couple of hundred metres in 3–4 m/s winds.
  Pick a large field, and take off **into the wind**.
* Heading comes from the gyro only (no magnetometer), so it drifts slowly;
  fine for 1–3 minute missions.
* A failed IMU can't be flown around: the motor stops and the plane glides
  with neutral controls. The simulation shows a survivable ~1.3 m/s
  touchdown, but it lands wherever the glide ends.

## Browser simulator

The same flight core also runs in the ground-station page, compiled to
WebAssembly (`sim/wasm/build.sh`), flying a JavaScript port of the aircraft
model (`sim/wasm/export_aircraft.py` exports the JSBSim coefficients). See
[ground-station.md](ground-station.md#simulator-in-the-browser). Check:
`node tests/test_browser_sim.js`.
