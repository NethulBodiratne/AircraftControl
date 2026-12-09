# Take-off, landing, landing gear and manual flying

## Take-off speeds (V1, VR, V2)

`core/takeoff_perf.{h,cpp}` computes, from the parameters and the air density
(barometer pressure and temperature):

| Speed | Meaning | How |
|---|---|---|
| VS | stall | sqrt(2 m g / (rho S CLmax)) |
| VR | rotate | 1.1 VS (`vspeeds_auto 0`: `rotate_speed_mps`) |
| V2 | take-off safety speed | 1.2 VS |
| V1 | decision speed | the highest speed from which the plane can still stop on the runway left (0.3 s reaction, no brakes); never above VR |

The ground roll is integrated in speed steps with thrust falling linearly from
`static_thrust_n` to zero at `prop_speed_mps`, drag (`cd0`), and rolling
resistance `runway_mu` x (weight - lift). The required distance is the roll to
VR plus 0.5 s of rotation; arming for a take-off mission is refused (event
"runway too short") when it exceeds `runway_length_m` (default **10 m**).

On the roll the ground speed is integrated from the accelerometer (blended
toward the airspeed once it reads something). Below V1 the take-off is aborted
(motor off, roll out) when:

* the acceleration is under 55 % of the prediction for the throttle reached
  (checked 1 s into the roll, or at 60 % of V1) - otherwise the speeds are
  re-planned with the measured thrust;
* the motor draws less than `motor_fail_a` at take-off power;
* the heading wanders more than 35 degrees.

Above V1 the take-off always continues. Rotation happens at VR. In the climb,
below V2 the nose is lowered in proportion to the missing speed, and speed above
V2 + 2 m/s raises the allowed climb rate (up to 2.5 x) so it becomes height.

Parameters: `vspeeds_auto`, `runway_length_m`, `runway_mu`, `mass_kg`,
`wing_area_m2`, `cl_max`, `cd0`, `static_thrust_n`, `prop_speed_mps`. The
ground station's *Developer -> Take-off & landing* tab shows the speeds and sets
the runway. The simulators set their stand-in airframe's own data at start-up.

## Landings

* **Approach**: with airspeed, pitch also holds VREF = 1.3 VS; below 3 m pitch
  gets twice the say in the sink rate.
* **Flare** starts at max(`flare_agl_m`, sink rate x `flare_tau_s`) and commands
  a sink rate of height / `flare_tau_s` (1.2 s): an exponential flare. The
  climb-rate loop runs at 4x gain there, starting from the attitude held, and a
  little power stays on until touchdown on normal landings (more if the speed
  falls below 1.2 VS). Glide-downs keep the motor off.
* **Rangefinder blind zone** (TF-Luna < 0.2 m): the height is carried down by
  the climb rate instead of jumping to zero.
* **Touchdown** is declared at zero height, or low and no longer sinking - not at
  `touchdown_agl_m` while still descending. Without a rangefinder: below 0.5 m
  and the sink has stopped.
* **After touchdown** a nose-wheel plane lowers its nose over 1.5 s; a tail
  dragger (`tail_dragger 1`) holds the stick back.

Results: JSBSim regression median touchdown sink 0.50 -> 0.37 m/s (39/39 pass);
browser simulator 0.16 - 0.27 m/s.

## Landing gear

`gear_type`: 0 none (hand launch), 1 fixed (default), 2 folding. Folding gear:
up above `gear_up_agl_m` in the climb or a holding pattern, down at the start of
the downwind leg and in every landing or failsafe phase, never retracted with
weight on the wheels. No approach until the down-lock (`gear_sw`) confirms -
otherwise go around and cycle the gear, twice, then land on the belly with the
motor off. In manual flying `gear up|down` (or the Manual panel button) moves
it; it comes down by itself below half `gear_up_agl_m` while descending.

## Fly-by-wire (manual flying)

`core/fly_by_wire.{h,cpp}` sits between every manual input and the control
loops. `fbw_mode 1` (default, stabilized): roll stick = bank (up to
`fbw_bank_max_deg`), pitch stick = climb/sink rate, centred sticks = wings level
and altitude hold (captured 0.3 s after letting go); attitude limits
`fbw_pitch_min/max_deg`, the stall protections (below 1.2 VS nose down, below
1.1 VS climb power) and, below 1.5 m, no more nose-up than the flare attitude.
`fbw_mode 0` (direct): sticks -> surfaces with deadband and `fbw_expo`. On the
ground both act as direct. Command: `fbw stab|direct`.

## Ground idle

When disarmed with nothing running, `FlightController::idle()` is true and the
board drops to a 25 Hz loop with every sensor at the slowest rate its health
check allows (5 Hz barometers/airspeed/battery/compasses, 12.5 Hz backup IMU),
TF-Luna at 5 frames/s, CPU at 80 MHz, the SAVE telemetry profile and Wi-Fi
modem sleep in station mode. The arm request ends it immediately. `SYS.psave`
reads 2.
