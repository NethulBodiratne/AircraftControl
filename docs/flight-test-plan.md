# From simulator to first autonomous flight

**Not started: no hardware has been bought yet.** Every step below is still
to be done.

Work through this in order. Do every step with the **propeller removed**
until it says otherwise. The v1 aircraft has no RC receiver: "manual" means
the ground station's Manual panel over Wi-Fi.

## 1. Simulation gate

- [ ] `sim/jsbsim/aircraft/v1plane/v1plane.xml` matches the built plane:
      weighed mass, measured CG, wing and tail dimensions, control throws,
      and (when available) the XFLR5 polars (see `simulation.md`). Export it
      to the browser simulator (`python3 sim/wasm/export_aircraft.py`).
- [ ] `python3 sim/regression.py --monte-carlo 100` passes.
- [ ] Every parameter you changed in the simulator is written down.

## 2. Bench: power and sensors (USB console, 115200 baud)

- [ ] **INA226 shunt reads R002 (2 mΩ)** before the board is ever powered
      from the pack. An R100 shunt reads 0.8 A full scale and burns at
      flight currents. `ina_shunt_mohm` = the marking.
- [ ] All 5 V bucks (servos, Pi, and the DevKitC-1's own) set to 5.1 V before anything is connected; trimmers glued.
- [ ] Boot message: `IMU ok`, `baro BMP280`, `INA226 ok`, `rangefinder
      VL53L1X`, `backup IMU ok`, `boom compass ok QMC5883L` (or QMC5883P),
      with a pitot fitted also `pitot baro ok`, `airspeed from the pitot
      barometer (as_src = 1)`.
      `status` shows `whoami 0x47`.
- [ ] `sensors` with the plane level and still: accel ≈ `0 0 -9.8` on both IMUs.
- [ ] Tilt the right wing down: roll goes **positive**. Nose up: pitch
      **positive**. Nose right: yaw **increases**. Fix `IMU_ROTATION` /
      `BACKUP_IMU_AXES` otherwise.
- [ ] Compasses: nose north and level, both read x positive, y near 0, z
      positive (northern hemisphere); fix `BOOM_MAG_AXES` otherwise. Then
      Calibrate compass and Motor test (Developer → Redundancy & compass).
- [ ] Rangefinder: hold a hand 0.5 m below it at 0°, 10° and 20° of tilt;
      `agl` ≈ 0.5 − the wheel offset, `valid 1`. Cover it: after a moment
      `status` shows `range 0` only if it stops reading; uncover: back to 1.
- [ ] Battery voltage within 0.05 V of a multimeter, 0 A with the motor off.
- [ ] Barometers: lift the plane 1 m, the static pressure drops about 12 Pa.
      Blow gently across the static holes: the static reading barely moves
      (a big change means the cap leaks or the holes sit in the wrong place).
- [ ] Pitot (if fitted): cover the tip, `aszero`; blow into it: airspeed rises.
- [ ] I2C: wiggle the boom compass lead while watching `sensors`; a
      "compass I2C bus recovered" message is fine, a lost main bus is not.
- [ ] Pi link ([vio.md](vio.md)): `vio` on the console shows the Pi alive
      within about 40 s of power-on, `clock` at or below 600 MHz and
      `throttled 0`. Arm with the propeller off: `vio_req 2`, the camera
      starts, `lag` stays under 100 ms and `dropped 0`; disarm: back to
      standby and a new folder in `/home/pi/flights`.
- [ ] Ground dongle: flash `firmware/Dongle` on the second ESP32-S3, plug it
      into the laptop, open its serial port in the ground station. `wifi` on
      the plane's console shows it joined; Link shows tier GOOD.
- [ ] FTM bench test ([radio-link.md](radio-link.md), "Bench test"): session
      lengths, offset, spread and reach; set `ftm_off20_m`, `ftm_sd20_m`,
      `ftm_reach_m`, `rssi_p0_dbm`, `rssi_exp`.
- [ ] Camera and IMU calibration ([vio-calibration.md](vio-calibration.md)):
      `calibrate` writes its files without complaints; the camera's place it
      prints agrees with a ruler. In one of the recorded pictures, find where
      the nose begins and set `nose_down_deg`.
- [ ] `calib` while turning the plane slowly by hand (a few °/s): it must not
      finish until you put it down.
- [ ] Pi power: note `batt_a` with `pi off`, in standby and armed (propeller
      off); the Pi should add roughly 0.05 A and 0.2 A at 11 V.

## 3. Bench: outputs

- [ ] With `esc_3d` as it will fly, power-cycle: the ESC stays silent and
      stopped through the whole start-up (its pin sends nothing until the
      parameters load). With a bidirectional ESC the boot message says
      "ESC: bidirectional".
- [ ] `servotest`: ROLL RIGHT → left aileron **down**, right aileron **up**;
      NOSE UP → elevator trailing edge **up**; NOSE RIGHT → rudder trailing
      edge **right** and the tail wheel steers the plane right. Fix any wrong
      one with `set srv_rev_xxx 1`, then `save`.
- [ ] Trim the neutral positions with `set srv_trim_..._us` and `save`.
- [ ] Measure the throws in degrees and set `ail_max_deg` etc.
- [ ] Folding gear only: trim `GEAR_UP_US`/`GEAR_DOWN_US` so the servo just
      reaches each hard stop (no buzzing, no warm servo after a minute), then
      `gear cal` with the plane held off the ground: Take-off & landing shows
      0 % up and 100 % down.
- [ ] Runway recognition: measure from the main wheels back to the tail wheel
      (`tail_edge_m`, here and in `aircraft-vio.conf`) and the camera's height
      standing (`cam_height_m`).
- [ ] 3D ESC (**needed for a short runway**: without reverse thrust the landing
      rolls 40–55 m on asphalt): `esc_3d 1`, propeller off: still at 1500 µs, backwards below.
      Then propeller on, restrained: the folding blades stay open in reverse.

## 4. Bench: safety logic (still no propeller)

- [ ] Mission 0 + ARM switch → refused (console says why).
- [ ] Mission 3 + ARM switch → two blips a second while it waits for the Pi, then fast blink for 5 s, then the
      motor spins up (take-off roll).
- [ ] Flip ARM off → motor stops **immediately**.
- [ ] Low battery (bench supply at 10 V) → arming refused.
- [ ] While armed on the bench: `save`, `erase`, `wifi ap` and `tlm off`
      are refused.
- [ ] Ground station Manual panel while armed: sticks move the surfaces;
      close the ground station → after 0.5 s the plane leaves manual flying
      (on the ground it rolls out and disarms).
- [ ] Shake the plane during the calibration flicker → it restarts
      calibration.
- [ ] `defaults` + reboot: re-check servo directions, trims, `esc_3d` and
      the compass and gear calibrations. Any firmware update that changes
      the parameter list starts from defaults the same way.

## 5. Ground tests (propeller ON, restrained, then on the runway)

- [ ] Weigh the plane ready to fly; set `mass_kg`. Thrust test with the watt
      meter at take-off throttle: set `static_thrust_n`. Enter the runway
      length and surface. Arming must not say "runway too short" (above about
      0.9 kg the 10 m strip is too short; see takeoff-landing.md).
- [ ] Restrained: arm with mission 2 (taxi). The surfaces still respond
      (rotate the plane by hand: the ailerons fight the roll).
- [ ] Taxi mission: it runs straight and stops. Tune `steer_kp` if it wanders.
- [ ] High-speed taxi: mission 3 with `takeoff_abort_s` set short (e.g. 2)
      so it aborts before lifting off. It tracks straight and brakes.
- [ ] Wi-Fi range walk with the motor running: note where telemetry stops.

## 6. First flights

1. Hand-launched glides, motor off, to check trim and CG.
2. Fly **by hand** from the ground station's Manual panel, stabilized mode,
   staying close (inside the Wi-Fi range). Download the log (`logs`,
   `dump N`) and compare the attitude estimate with what you saw.
3. At a safe height, press **Glide down** and watch it land itself.
   Until step 5 is done: `eco 0`, so that nothing flies slower than the fixed throttle.
4. In-flight calibration (mission 5), then autonomous orbits at height over
   a large field. Increase `target_alt_m` gradually; tune with the logs and
   the simulator, not by guessing in the field.
5. **Stall speed**, by hand, 40 m up or more, into the wind: throttle back slowly,
   holding height, until a wing or the nose drops; recover with power. From the log take the
   slowest steady speed and set `cl_max` = 2·m·g / (1.225 · wing area · speed²). Then the best
   range speed ([best-range-speed.md](best-range-speed.md)): `eco 1`, `eco_margin 1.5`, mission 5
   with `cal_mask 16` at 20 m; then orbits; 1.3 only when those look calm.
6. Only then a full autonomous **circuit** (mission 3), over a large field:
   it aims for the take-off point and touches down in the first 2 m past the edge in the simulator (takeoff-landing.md).
7. **Original runway**: set *Camera picture delay* on the ground first (wave a
   hand past the lens, or tilt the plane and compare the picture with the
   horizon display). Fly twice from the same spot with the landing place left at
   "this flight's take-off point" and only watch what the ground station finds;
   choose the original runway, with the question on, once that is right.
8. Every flight records the camera and IMU on the Pi. Replay the recordings
   (`aircraft-replay`, [vio-calibration.md](vio-calibration.md)), and compare the `$NAV` track with what you saw,
   before the guidance is allowed to steer by it (phases 5–6 of the VIO plan).

## Field rules

* Always take off **into the wind**. The plane lands back at the take-off
  point, from the other end if the wind has turned.
* Large open field, nobody downwind, nothing tall within a few hundred metres.
* Check `status` before every flight: calibrated, no faults, battery full.
* Keep the logs; they are how you improve the simulation model.
