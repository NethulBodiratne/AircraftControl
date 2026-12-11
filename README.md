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
| Calibration (ground, weight & balance, in flight) | [docs/inflight-calibration.md](docs/inflight-calibration.md) |
| Telemetry protocol | [docs/telemetry-protocol.md](docs/telemetry-protocol.md) |
| Hardware, wiring, conventions | [docs/hardware.md](docs/hardware.md), [docs/wiring.md](docs/wiring.md), [docs/conventions.md](docs/conventions.md) |
| Real aircraft model (from XFLR5) | [docs/aero-analysis.md](docs/aero-analysis.md) |
| Before flying | [docs/flight-test-plan.md](docs/flight-test-plan.md) |

---

## Original project notes (first version)


This project has two variations. <br>
A. Arduino Flight Controller. aircraft_control1_Ardu.ino: C++ code which reads sensors to fly the plane in various modes. Designed to run on an Arduino. <br>
B. Raspberry Pi Flight Controller. aircraft_controlX_RPi.py: Python code that senses the orientation of an aircraft and adjusts accordingly. Designed to run on a SenseHat. <br>

A. Arduino Flight Controller <br>
A1. Overview <br>
This project is an autonomous flight controller for a 3D-printed aircraft I designed, written in Arduino C++. It utilizes multiple flight modes, onboard sensors, and a state-machine architecture to execute predefined flight plans, including takeoff, level flight, landing, and holding patterns. It also logs all events to an SD card for post-flight analysis. Flight modes are selected by digital pins, and each mode corresponds to a different flight plan (e.g, stopped, taxi, short flight, etc.).

A2. Sensors <br>
A list of sensors the software uses includes: <br>
1. IMU (Gyroscope & Accelerometer) for sensing the orientation of the plane.
2. Distance Sensor (Ultrasonic or ToF) mounted underneath the plane to detect altitude.
3. Magnetometer for detecting heading.

A3. Flight Plans <br>
Binary Input  |  Mode Name                 |  Description                                                          | <br>
0000          |  MODE_RESET_SENSORS        |  Resets sensors after ensuring plane is stationary                    | <br>
0001          |  MODE_STOPPED              |  Parks the plane and checks if it's stationary                        | <br>
0010          |  MODE_TAXI                 |  Taxi the plane on the runway                                         | <br>
0011          |  MODE_TAKEOFF_LEVEL_LAND   |  Takeoff --> Level flight for set duration --> Landing                | <br>
0100          |  MODE_HOLDING_PATTERN      |  Takeoff --> Holding pattern (circular) for duration --> Landing      | <br>

Additional modes can be added by expanding the Mode enum and updating the switch logic in loop().

A4. Logging <br>
Flight logs are saved to flight_log.txt on the SD card and display information on events with timestamps. Examples of the display include: <br>
Time: 00 MIN : 05 SEC : 024 MSEC - Entered MODE_TAXI <br>
Time: 00 MIN : 10 SEC : 011 MSEC - Plane has completed taxi and stopped. <br>
Time: 00 MIN : 12 SEC : 345 MSEC - Error: Plane is not stationary as expected! <br>

A5. Errors/Unexpected Behaviour <br>
If an error or an unexpected behaviour occurs, the system will record the time and error details in the flight log and trigger the error LED.


A6. To Be Completed <br>
- Implement full takeOff(), land(), and holdingPattern() logic.
- Add PID control for altitude and orientation.
- Integrate GPS for more complex flight patterns.
- Improve getCurrentAltitude() accuracy.
- Implement telemetry over serial or RF.


