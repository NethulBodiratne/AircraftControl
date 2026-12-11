# Take-off, landing, landing gear and manual flying

## Take-off speeds (V1, VR, V2)

`core/takeoff_perf.{h,cpp}` computes, from the parameters and the air density
(barometer pressure and temperature):

| Speed | Meaning | How |
|---|---|---|
| VS | stall | sqrt(2 m g / (rho S CLmax)) |
| VR | rotate | 1.1 VS (`vspeeds_auto 0`: `rotate_speed_mps`) |
| V2 | take-off safety speed | 1.2 VS |
| V1 | decision speed | the highest speed from which the plane can still stop on the runway left (0.3 s reaction; braking as fitted, below); never above VR |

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
below V2 the nose is lowered in proportion to the missing speed (speed before
height), and below 1.1 VS the throttle goes to climb power.

### Braking: reverse thrust and spoilers

The wheels have no brakes. Two things slow the plane on a rejected take-off
and after every landing (phase ROLLOUT):

* **Reverse thrust** (`esc_3d 1`, needs a bidirectional ESC - see
  [wiring.md](wiring.md)): the motor runs backwards at `brake_rev` (0.6) of
  full throttle, tapering off below 2.5 m/s and stopping at 0.5 m/s (ground
  speed integrated from the accelerometer) or after 8 s, so the plane stops
  instead of backing up. A fixed-pitch propeller turning backwards pushes
  about half as hard as forwards, and reversing takes about 0.3 s more.
* **Spoilers**: both ailerons trailing edge up by `brake_spoiler_deg` (15°).
  This dumps some lift (more weight on the wheels) and adds drag.

V1 uses whichever is fitted. For the real plane's data (0.81 kg, 7.5 N
static thrust, hard 10 m strip, μ 0.05):

| Braking | Deceleration at 3 m/s | V1 (VR 7.0 m/s) |
|---|---|---|
| none, coasting | 0.56 m/s² | 2.9 m/s |
| spoilers only | ~0.6 m/s² | 3.0 m/s |
| reverse 30 % + spoilers | 2.0 m/s² | 4.7 m/s |
| reverse 60 % + spoilers (default) | 3.4 m/s² | 5.5 m/s |
| reverse 100 % + spoilers | 5.3 m/s² | 6.1 m/s |

On a 15 m strip reverse thrust lifts V1 all the way to VR. Pushing the
plane down with the elevator does almost nothing: at these speeds the
tail's down-force is a few tenths of a newton, and on a 0.05 rolling
resistance that is ~0.01 m/s² - and on a tail dragger the stick must stay
back anyway to keep it from nosing over. Reverse thrust does not tip the
plane forward the way wheel brakes would, because it pushes at the
propeller hub, close to the height of the CG. Rudder authority is poor in
reversed prop wash; the tail wheel steers. Check on the bench that the
folding blades stay open at `brake_rev` (reverse thrust pushes them
toward the folded position). Event `EV_BRAKE` reports the speed braked from.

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
* **Rangefinder**: TF-Luna (0.2-8 m) or VL53L1X (0.04-1.3 m in sunlight);
  the flare starts near 1 m, inside either's range. Above 15 m in the climb,
  cruise or orbit the app drops it to 5 readings/s.
* **Rangefinder blind zone** (TF-Luna < 0.2 m): the height is carried down by
  the climb rate instead of jumping to zero.
* **Touchdown** is declared at zero height, or low and no longer sinking - not at
  `touchdown_agl_m` while still descending. Without a rangefinder: below 0.5 m
  and the sink has stopped.
* **After touchdown** a nose-wheel plane lowers its nose over 1.5 s; a tail
  dragger (`tail_dragger 1`) holds the stick back.

Results: JSBSim regression median touchdown sink 0.50 -> 0.37 m/s (39/39 pass);
browser simulator 0.16 - 0.27 m/s.

Later changes: near the ground the flare uses a climb rate from the
rangefinder and the accelerometer only (the barometer lags and is disturbed
by ground effect, which read the sink about 0.1 m/s too low), the VL53L1X runs
at up to 40 Hz below 15 m, `flare_tau_s` is 0.9 and `flare_pitch_deg` 9 (the
tail-down attitude of the planned gear is 10°). JSBSim touchdown sink: mean
0.46 -> 0.39 m/s, median 0.37 -> 0.33, 90th percentile 0.91 -> 0.68. A
tail dragger holds its touchdown attitude + 2° in the roll-out (full up
elevator at flying speed lifted it off again), and emergency landings level
the wings below 3 m.

## Landing gear

The planned gear (geometry in the landing gear workbench linked from the
build plan): a tail dragger whose mains fold **forward** into a bay under
the pod floor. Each leg swings about one tilted hinge pin (36° forward,
106° of swing); one ES9051 servo drives both through short links. The legs
are 3 mm carbon rods in printed 10 × 4 mm fairings (no metal), with
20 × 4 mm TPU wheels. The ground force in a landing passes the hinge on the
down-stop side, so the legs press onto their stops and the servo carries no
landing load; the rods are the springs (about 0.6 mm of wheel travel per
newton).

`gear_type`: 0 none (hand launch), 1 fixed (default), 2 folding. Folding gear:
up above `gear_up_agl_m` in the climb or a holding pattern, down at the start of
the downwind leg and in every landing or failsafe phase, never retracted with
weight on the wheels. Its position comes from the gear servo's own
potentiometer (wiper wire to A3, `gear_fb_up`/`gear_fb_down` from the bench
calibration `gear cal`) - no separate down-lock switch: down and locked at
90 % of the travel, jammed if not there `gear_transit_s` + 0.5 s after the
command. No approach until it is down and locked - otherwise go around and
cycle the gear, twice, then land on the belly with the motor off. A
retraction that jams (EV_GEAR_JAM) is lowered again and stays down for the
rest of the flight. Without feedback (no wire, not calibrated, or a reading
far outside the calibrated travel) the gear counts as moved after
`gear_transit_s`. In manual flying `gear up|down` (or the Manual panel
button) moves it; it comes down by itself below half `gear_up_agl_m` while
descending. TKO telemetry: `gear` state and `gear_pos` (0-100 %, 255 = no
feedback).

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
rangefinder at 5 frames/s, CPU at 80 MHz, the SAVE telemetry profile and Wi-Fi
modem sleep in station mode. The arm request ends it immediately. `SYS.psave`
reads 2.

With a Pi power switch (`PIN_PI_POWER`, see [wiring.md](wiring.md)) the Pi Zero
is also switched off after `pi_off_s` (120 s) of idle and back on as soon as
idle ends; it needs about 40 s to boot and start streaming.
