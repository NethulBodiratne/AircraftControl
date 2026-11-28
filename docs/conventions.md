# Sign conventions (standard aerospace)

The whole project — the firmware, the simulator model and the plots — uses
one convention, defined in `firmware/AircraftControl/src/core/fc_types.h`.

## Axes and attitude

* Body axes **FRD**: x forward (nose), y right (right wing), z down.
* Earth axes **NED**: North, East, Down. (Altitudes are shown "up
  positive" for readability.)
* **Roll φ > 0**: right wing down. **Pitch θ > 0**: nose up.
  **Yaw ψ > 0**: nose right (clockwise seen from above).
* Body rates p, q, r follow the right‑hand rule about x, y, z.
* The accelerometer reports **specific force**. Level and at rest it reads
  (0, 0, −9.81) m/s².

## Control surfaces (deflection in degrees)

| Surface | Positive deflection | Moment produced |
|---|---|---|
| Elevator δe | trailing edge **down** | nose **down** |
| Each aileron | trailing edge **down** on that surface | — |
| Combined aileron δa = (δR − δL)/2 | right TE down, left TE up | roll **left** |
| Rudder δr | trailing edge **left** | nose **left** |

So for the pilot‑style commands used inside the controller:

| Command | Effort > 0 means | Surfaces |
|---|---|---|
| roll | roll right | left aileron TE down, right aileron TE up |
| pitch | nose up | elevator TE up (δe < 0) |
| yaw | nose right | rudder TE right (δr < 0) |

`tests/test_main.cpp` checks every row of these tables, and
`servotest` on the console moves the real servos through them so you can
confirm with your eyes. If a surface moves the wrong way, set that servo's
`srv_rev_*` parameter to 1 (don't change the code).
