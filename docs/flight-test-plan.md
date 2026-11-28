# From simulator to first autonomous flight

Work through this in order. Do every step with the **propeller removed**
until it says otherwise.

## 1. Simulation gate

- [ ] `sim/jsbsim/.../trainer3d.xml` updated with your aircraft's mass, CG,
      wing and tail dimensions, and control throws (see `simulation.md`).
- [ ] `python3 sim/regression.py --monte-carlo 100` passes.
- [ ] Every parameter you changed in the simulator is written down.

## 2. Bench: sensors (USB console, 115200 baud)

- [ ] Boot message shows `IMU ok`, `baro ok` (and rangefinder/airspeed if
      fitted). `status` shows `whoami 0x47`.
- [ ] `sensors` with the plane level and still: accel ≈ `0 0 -9.8`.
- [ ] Tilt the right wing down: `status` roll goes **positive**. Nose up:
      pitch goes **positive**. Turn the nose right: yaw **increases**.
      If not, fix `IMU_ROTATION` in `board_config.h`.
- [ ] Rangefinder: hold a hand 0.5 m below it; `sensors` shows ≈ 0.5 and
      `valid 1`.
- [ ] Battery voltage matches a multimeter (±0.1 V); otherwise adjust
      `BATTERY_DIVIDER`.
- [ ] Baro: run `sensors`, lift the plane 1 m, run `sensors` again: the
      pressure should drop by about 12 Pa. (While disarmed the altitude
      estimate is held at 0 on purpose.)

## 3. Bench: outputs

- [ ] `servotest`: ROLL RIGHT → left aileron **down**, right aileron **up**;
      NOSE UP → elevator trailing edge **up**; NOSE RIGHT → rudder trailing
      edge **right** (and the nose wheel steers right). Fix any wrong one
      with `set srv_rev_xxx 1`, then `save`.
- [ ] Trim the neutral positions with `set srv_trim_..._us` and `save`.
- [ ] Measure the throws in degrees and set `ail_max_deg` etc.
- [ ] Calibrate the ESC range (ESC manual), then check it stays silent and
      disarmed through power‑up.

## 4. Bench: safety logic (still no propeller)

- [ ] Mission 0 + ARM switch → refused (console says why).
- [ ] Mission 3 + ARM switch → status LED fast blink for 1.5 s, then the
      motor spins up (take‑off roll).
- [ ] Flip ARM off → motor stops **immediately**.
- [ ] Unplug the battery sense wire or use a low battery → arming refused.
- [ ] RC: switch channel 5 high while armed → MANUAL, sticks move the
      surfaces; switch the transmitter off → after 0.5 s the console shows
      "RC signal lost", and the controller switches to the failsafe landing.
- [ ] Shake the plane during the calibration flicker → it restarts
      calibration.

## 5. Ground tests (propeller ON, restrained, then on the runway)

- [ ] Restrained: arm with mission 2 (taxi). Check the motor power and that
      the surfaces still respond (rotate the plane by hand: the ailerons
      fight the roll).
- [ ] Taxi mission on the runway: it should run straight and stop.
      Tune `steer_kp` if it wanders.
- [ ] High‑speed taxi: mission 3 with `takeoff_abort_s` set short (e.g. 2)
      so it aborts before lifting off. Check that it tracks straight.

## 6. First flights: pilot in command

1. Fly **manually** first (channel 5 high from arming) to trim the plane
   and check its CG. Download the log (`logs`, `dump N`) and compare the
   attitude estimate with what you saw.
2. At a safe height (> 20 m), switch channel 5 to **AUTO**. The autopilot
   holds altitude in an orbit, then lands with the descending orbit. Stay
   ready to flip back to MANUAL.
3. Increase `target_alt_m` gradually. Tune using the logs and the
   simulator, not by guessing in the field.
4. Only when step 2 is boring: let it do a full autonomous **circuit**
   (mission 3) with the RC override ready.

## Field rules

* Always take off **into the wind**. The circuit lands into the wind on the
  same heading.
* Large open field, nobody downwind. Without GPS the landing point drifts
  with the wind.
* Check `status` before every flight: calibrated, no faults, battery full.
* Keep the logs; they are how you improve the simulation model.
