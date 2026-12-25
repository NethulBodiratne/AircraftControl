# Calibration: what the plane can learn by itself

The real aircraft's weight, balance point and control response are only known
once it is built. Some of that is measured on the ground, the rest the flight
controller learns in the air. In the ground station: **Developer → Calibration**.

## On the ground

| Item | How | Console |
|---|---|---|
| Level & gyro | Keep the plane still and level for ~3 s (also done at every power-up; a slow steady turn is noticed and refused, [vio-calibration.md](vio-calibration.md)). | `calib` |
| Airspeed zero | Shade the pitot from wind, motor off. | `aszero` |
| Battery voltage | Measure the pack with a multimeter and type the value in; the ground station computes the divider correction. | `set batt_scale X` |
| Servo directions | Each surface moves for 1.5 s; answer "did it move this way?"; a "no" reverses that servo. | `servotest`, `set srv_rev_* 1` |
| Servo centres | ±5 µs buttons per surface until it is exactly neutral. | `set srv_trim_*_us N` |

`save` keeps everything in flash.

## Weight & balance

Weigh the finished plane **with its battery**, and balance it on two fingertips
under the wings; measure the balance point from the wing's leading edge. The
calculator gives:

* the balance point as % of the wing chord, the recommended range, and the
  **static margin** with a verdict (tail-heavy planes are unstable and must not
  fly; very nose-heavy planes may not flare);
* wing loading and **stall speed** (wings level, and at 30° / 45° bank), and
  suggested rotate / approach / cruise speeds.

"Use stall speed for warnings" feeds the STALL / AIRSPEED LOW warnings;
"Send speeds to flight controller" sets `rotate_speed_mps` and
`cruise_speed_mps` (used when a pitot is fitted). The neutral point and
maximum lift coefficient come from the aircraft model — the v1 model's estimates for now,
your XFLR5 model later.

The flight controller cannot measure weight or balance reliably by itself,
so this check has to happen on the ground before the first flight.

## In flight (mission 5, or during any circuit's straight legs)

Choose the items (parameter `cal_mask`: 1 trims, 2 cruise throttle, 4 roll
gains, 8 pitch gains, 16 best cruise speed), select mission 5 and arm. The plane takes off, flies a
racetrack at the cruise altitude (straight legs of `tune_leg_s`, 180° turns),
learns in the straight legs and lands when everything is done or after
`tune_time_s`.

| Item | What it does |
|---|---|
| Trims | Averages the aileron/elevator effort the controllers need in steady flight and moves it into `trim_roll` / `trim_pitch`, giving the integrators back the same amount so nothing jumps. Compensates warped wings, CG offset, motor torque, servo-horn errors. |
| Cruise throttle | Without a pitot: adjusts `thr_cruise` until level flight needs the designed cruise attitude (`pitch_trim_deg`). Nose-high means slow, so power goes up. It never takes away more than 0.05, because too slow is closer to the stall than too fast. Skipped when a pitot controls the speed. Runs after the gain tests. |
| Best cruise speed | With an airspeed sensor: after the trims and gain tests, flies level at five airspeeds from `cal_spd_lo` to `cal_spd_hi` × the cruise speed (never below 1.2 × `rotate_speed_mps`), settles 3 s and averages 5 s of power at each: battery V × A from the current sensor, or throttle^1.5 as an estimate without one. Fits power = a + b·v + c·v² and sets `cruise_speed_mps` to the speed of least power per metre (`cruise_obj` 0, range: v = √(a/c)) or of least power (`cruise_obj` 1, endurance: v = −b/2c), limited to the tested range and to at least 1.2 × the rotate speed. The racetrack keeps its size at every speed (legs shortened, bank steepened when faster). Adds about a minute to the calibration flight. **Without one** the speeds are the plane's own estimate ([best-range-speed.md](best-range-speed.md); needs the camera): it waits until that is trusted, flies three speeds from the slowest safe one upwards, and the result stays with the tuner; `cruise_speed_mps` is left alone. On its own (`cal_mask 16`) this fits into `max_flight_s 180`; together with the other items set 360, or the sweep is skipped with a message. Shown with its power curve in Developer → Calibration (SPD message). |
| Roll / pitch gains | Three small doublets per axis (aileron ±25 % for 0.3 s, elevator ±15 % for 0.25 s) measure the response in rad/s per unit of effort. The attitude gains are scaled by reference ÷ measured, limited to ×0.4…×2.5. The reference values (`ref_roll_eff`, `ref_pitch_eff`) are what the original 1 m model (`trainer3d`) measures, which the gains were tuned on; the v1 model flies the same gains. |

Safety limits: learning only in steady, straight, level flight; doublets only
above 5 m AGL and aborted beyond 25° bank or 20° pitch; the normal fault and
failsafe logic always has priority. Fly the normal circuit (mission 3)
successfully first.

Results show live in the ground station (CAL message). `save` keeps them;
otherwise a power-cycle discards them.

### Low-energy protection

The calibration work exposed a general risk: if the elevator is too weak, or
the plane is slow in a turn, the altitude hold runs out of elevator and the
plane stalls. The flight core now detects **elevator at full nose-up while not
climbing** for 0.4 s. It then limits bank to 10°, caps the pitch target and
adds climb power until it recovers (fault bit LOW_ENERGY, warning "STALL" in
the ground station). Without a pitot this is the stall warning.

### Tested

`sim/regression.py` flies the calibration on the v1 model and on a plane
that differs from the model: ailerons at 50 %, elevator at 60 % and a warped
wing (`--ail-effect 0.5 --elev-effect 0.6 --roll-asym 0.004`), in wind and
turbulence. It measured ×1.8 on both axes (true values ×2.0 and ×1.7), learned
the roll trim, and landed. The browser simulator test
(`tests/test_browser_sim.js`) repeats this with the WebAssembly build.
