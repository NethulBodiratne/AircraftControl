# AircraftControl

Autonomous flight controller for a 3D-printed plane: portable C++ flight
core (ESP32 / Arduino), a JSBSim software-in-the-loop simulator that runs the
same code, and a ground station.

| | |
|---|---|
| Flight software | `firmware/AircraftControl` (Arduino IDE / arduino-cli, PlatformIO) |
| Simulator | `python3 sim/sil.py --mission circuit --plot` — see [docs/simulation.md](docs/simulation.md) |
| Ground station | `python3 ground/gcs.py` — see [docs/ground-station.md](docs/ground-station.md) |
| Fly the simulator from the ground station | `python3 sim/sil.py --gcs` + `python3 ground/gcs.py --link udp` |
| Simulator in the browser (no install) | open `ground/web/index.html` → Start the simulator |
| Camera navigation (Pi Zero 2 W, Basalt VIO) | `pi/vio` — see [docs/vio.md](docs/vio.md) |
| Timing, power and how to profile | [docs/performance.md](docs/performance.md), `tests/profile` |
| Calibration (ground, weight & balance, in flight) | [docs/inflight-calibration.md](docs/inflight-calibration.md) |
| Telemetry protocol | [docs/telemetry-protocol.md](docs/telemetry-protocol.md) |
| Radio link, ranging, navigation | [docs/radio-link.md](docs/radio-link.md) |
| Take-off, landing, manual flying | [docs/takeoff-landing.md](docs/takeoff-landing.md) |
| Redundant sensors | [docs/redundancy.md](docs/redundancy.md) |
| Obstacle detection | [docs/obstacle-detection.md](docs/obstacle-detection.md): which neural network, how it was tested, limits |
| Flight plans (points round the dongle) | [docs/flight-plan.md](docs/flight-plan.md) |
| No-fly areas, return and land | [docs/no-fly.md](docs/no-fly.md) |
| Best range speed (self-tuning) | [docs/best-range-speed.md](docs/best-range-speed.md) |
| Held for later | [docs/deferred.md](docs/deferred.md) |
| Hardware, wiring, conventions | [docs/hardware.md](docs/hardware.md), [docs/wiring.md](docs/wiring.md), [docs/conventions.md](docs/conventions.md) |
| Real aircraft model (from XFLR5) | [docs/aero-analysis.md](docs/aero-analysis.md) |
| Before flying | [docs/flight-test-plan.md](docs/flight-test-plan.md) |

---

## The v1 aircraft

> **No hardware exists yet.** No parts have been bought, nothing has been
> bench-tested and nothing has flown. Every result in this repository comes
> from simulators, tests on PCs and CI machines, or published figures.

A 2 m, about 0.8–1.25 kg 3D-printed plane with the motor in the nose, a
tail wheel and folding main legs, flown from an ESP32-S3-DevKitC-1 N16R8
(the default build for "ESP32S3 Dev Module" is its `DEVKITC1_V1` profile:
Wi-Fi telemetry, landing gear, Pi Zero power switch, boom compass on its own
I2C bus; the Arduino Nano ESP32's `NANO_ESP32_V1` profile is kept). No GPS and no RC
receiver: manual flying is from the ground station over Wi-Fi, and the
autopilot steers by the camera and the radio ranges, to about 10 m.
A Pi Zero 2 W with a Camera Module 3 Wide records each flight and runs
visual-inertial odometry; the flight computer turns that, and radio ranges to
a ground "dongle" on the laptop, into a position, wind and height estimate.
The simulators fly a JSBSim model of this plane at 1.0–1.25 kg.

## First version (kept for reference)

The files at the top of the repository (`aircraft_control1_Adru.ino`,
`test_aircraft_control1_Ardu.ino`, `aircraft_control*_RPi.py`,
`PID_control1.py`) are the first draft, an Arduino and a Raspberry Pi
Sense HAT version. They are not built or used by anything here; the same
draft is on the `obsolete-rough-draft` branch.
