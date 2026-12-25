# Take-off, landing, landing gear and manual flying

## Waiting until everything is ready

After the arm request (hold to ARM, or the switch) the normal arming checks
run first: IMUs, calibration, battery, barometers, runway, mission, plane
still. If one fails, arming is refused at once, as before. Then the plane
sits in **WAITRDY**, disarmed with the motor off, until these are ready:

| Item | Ready when | Skipped for |
|---|---|---|
| Pi | it reports "ready" ([vio.md](vio.md)); asked for with `vio_enable` 1 and 2 | taxi, `vio_enable 0` (no Pi fitted) |
| Rangefinder | it reads the ground within 0.3 m with the plane on its wheels | taxi |
| Gear | `gear_type 2`: confirmed down | fixed gear |
| Ground link | heard, and not slim or in long-range mode | USB-only boards |
| Flight log | a warning only, never waited for | |

When all are ready it counts down 5 s (`arm_countdown_s`). In its last 3 s the
ground station beeps short, short, long; the motor starts as the long one ends.
That is the only sound before a normal take-off. The last 1.5 s of it are the ARMING phase. An
item that fails again during the countdown puts it back to waiting; in the
last 1.5 s it cancels. Until the roll starts these cancel it: DISARM or the
switch released, the link lost, the plane moved or tilted by 10°. A normal
check that fails refuses the arming.

After `ready_wait_s` (60 s) it gives up and names each missing item. "Hold to
take off anyway" (`arm override`) skips the waiting for the items in the table,
still counts down, and never skips the normal checks; `vio_enable 2` still
needs a Pi that answers. The code is `core/readiness.h` and
`FlightController::runWaitReady`.

Why: a Pi switched off on the ground used to come up after the take-off.
In 40 simulated cold starts with a 20 s boot, waiting brings the median time to
locate the dongle from 37 to 16 s and the mean flight from 154 to 114 s, the
same as with a Pi that was never off.

## Take-off speeds (V1, VR, V2)

`core/takeoff_perf.{h,cpp}` computes, from the parameters and the air density
(barometer pressure and temperature):

| Speed | Meaning | How |
|---|---|---|
| VS | stall | sqrt(2 m g / (rho S CLmax)) |
| VR | rotate | 1.15 VS (`vspeeds_auto 0`: `rotate_speed_mps`) |
| V2 | take-off safety speed | 1.2 VS |
| V1 | stopping speed | the highest speed from which the plane can still stop on the runway left (0.3 s reaction; braking as fitted, below); never above VR |

The ground roll is integrated in speed steps with thrust falling linearly from
`static_thrust_n` to zero at `prop_speed_mps`, drag (`cd0`), and rolling
resistance `runway_mu` x (weight - lift). The required distance is the roll to
VR plus 0.5 s of rotation; arming for a take-off mission is refused (event
"runway too short") when that plus 25 % (`runway_margin`) exceeds
`runway_length_m`. With `runway_length_m` 0 (the default: the runway is not
chosen yet) the shortest runway allowed is taken as the length: the required
distance + 25 %.

### How much runway the plane needs

The distance grows with the square of the mass (more speed to reach, less
acceleration to reach it with). With the default data (CLmax 1.1, 0.29 m²,
hard surface):

| Mass | Static thrust at take-off throttle | VS / VR | Take-off distance | Shortest runway (+ 25 %) |
|---|---|---|---|---|
| 0.81 kg (first estimate, too light) | 7.5 N | 6.4 / 7.3 m/s | 7.7 m | 9.6 m |
| **0.95 kg (expected, the default)** | 7.5 N | 6.9 / 7.9 m/s | 9.8 m | 12.2 m |
| 1.0 kg | 7.5 N | 7.1 / 8.1 m/s | 10.6 m | 13.3 m |
| 1.1 kg | 6.2 N (simulated 8×6 prop at 0.85 throttle) | 7.4 / 8.5 m/s | 14.5 m | **18.1 m** |
| 1.25 kg | 6.2 N | 7.9 / 9.1 m/s | 18.5 m | 23.2 m |

Weigh the finished plane, run the thrust test, enter `mass_kg` and
`static_thrust_n`, and the plane works out its own shortest runway; so it does
when the XFLR5 data changes `cl_max` or `cd0`. This is for take-off with no
wind. The landing needs less, **if** the motor controller can reverse
(`esc_3d 1`): 11–15 m of roll in the simulator after a landing. Without reverse thrust it rolls
40–55 m on asphalt and a runway of this length is far too short.

### The take-off roll

The ground speed is integrated from the accelerometer alone (forward
specific force minus the gravity part of the pitch attitude); it measures
distance along the runway. The take-off is aborted (motor off, braking,
roll out) when:

* the acceleration is under 55 % of the prediction for the throttle reached
  (checked 1 s into the roll, or at 60 % of V1) - otherwise the speeds are
  re-planned with the measured thrust;
* the motor draws less than `motor_fail_a` at take-off power;
* below V1 and before rotation: the heading wanders more than 35 degrees.

The first two abort **at any speed** before lift-off. With one motor there
is nothing to continue on: above V1 the plane may not stop on the runway
left, but braking still runs it off the end slower than full power would.

**Rotation** happens at VR on the airspeed when both the pitot and the
integrated speed are healthy (a pitot reading under 40 % of the integrated
speed above half VR counts as blocked), and on the integrated speed alone
without a usable pitot. Rotating on airspeed matters in a tailwind, where
ground speed over-reads what the wing feels. In the climb, below V2 the
nose is lowered in proportion to the missing speed (speed before height),
and below 1.1 VS the throttle goes to climb power.

### Braking: reverse thrust and spoilers

The wheels have no brakes. Two things slow the plane on a rejected take-off
and after every landing (phase ROLLOUT):

* **Reverse thrust** (`esc_3d 1`, needs a bidirectional ESC - see
  [wiring.md](wiring.md)): the motor runs backwards. **After a landing only as hard as needed**: an
  even deceleration that stops the plane within `brake_stop_frac` (0.8) of the
  runway, never softer than `brake_mps2` (1.5 m/s²), brought in over about half a
  second and corrected by how the plane really slows down. On a 20 m runway the
  throttle peaks at 63-75 % instead of 100 %, the motor does about 60 % less work and the
  plane slows with at most 3.5 instead of 5 m/s². On a longer runway it is gentler still.
  Full (`brake_rev`, 1.0) on a rejected take-off, with more than 1.2 m/s of wind across
  (a long roll would drift off the side), when the runway is too short, or always with
  `brake_mps2 0`. It stops at 0.5 m/s (2.2 m/s without the
  camera, when the speed after a landing is only a guess: the rest is rolled out) (ground
  speed integrated from the accelerometer), when the gyro and the
  along-runway acceleration have been still for 0.5 s (event "braking
  stopped: the plane is still"), or after 8 s - so the plane never backs up.
  It is not used after a gear-up landing (the propeller is next to the
  ground) or with a failed motor. A fixed-pitch propeller turning backwards
  pushes about half as hard as forwards, and reversing takes about 0.3 s
  more.
* **Spoilers**: both ailerons trailing edge up by `brake_spoiler_deg` (30°).
  This dumps lift (more weight on the wheels) and adds drag. Once the plane is
  slower than 0.88 VS with its wheels down, the elevator goes to full up as
  well: it presses the tail wheel down and stands in the wind. Not sooner: at
  flying speed it would lift the plane off again.

Both wait (they work as one) while the rangefinder says the plane has
bounced back above 15 cm, and while a wing is down more than 4°: the
ailerons then need all their travel to level the wings. After a landing more
than 20° off the runway's heading (a glide-down in a field), the steering
counts at most 15° of heading error, so it turns back towards the runway's
heading gently instead of swerving at speed.

V1 uses whichever is fitted. For the default data (0.95 kg, 7.5 N, hard
10 m strip, μ 0.05; it needs 9.8 m, so 12.2 m is the shortest allowed):

| Braking | Deceleration at 3 m/s | V1 (VR 7.9 m/s) |
|---|---|---|
| none, coasting | 0.55 m/s² | 2.9 m/s |
| spoilers only | 0.6 m/s² | 2.9 m/s |
| reverse 30 % + spoilers | 1.8 m/s² | 4.5 m/s |
| reverse 60 % + spoilers | 3.0 m/s² | 5.2 m/s |
| reverse 100 % + spoilers (default) | 4.6 m/s² | 5.8 m/s |

On a 15 m strip reverse thrust lifts V1 to 7.3 m/s (7.9 is VR). Pushing
the plane down with the elevator does almost nothing: at these speeds the
tail's down-force is a few tenths of a newton, and on a 0.05 rolling
resistance that is ~0.01 m/s² - and on a tail dragger the stick stays back
anyway to keep it from nosing over. Reverse thrust does not tip the plane
forward the way wheel brakes would, because it pushes at the propeller hub,
close to the height of the CG. Rudder authority is poor in reversed prop
wash; the tail wheel steers. Check on the bench that the folding blades stay
open at `brake_rev` (reverse thrust pushes them toward the folded position).
Event `EV_BRAKE` reports the speed braked from.

Parameters: `vspeeds_auto`, `runway_length_m`, `runway_mu`, `mass_kg`,
`wing_area_m2`, `cl_max`, `cd0`, `static_thrust_n`, `prop_speed_mps`. The
ground station's *Developer -> Take-off & landing* tab shows the speeds and sets
the runway. The simulators set their airframe's own data at start-up.

## Navigation: where the plane lands

`land_at` says what the landing circuit steers by:

| `land_at` | Landing |
|---|---|
| 1 (default) | by position, at this flight's take-off point |
| 2 | by position, on the runway the ground station names (the session's original runway, [ground-station.md](ground-station.md)); until it is known and confirmed the plane circles beside it. A low battery or the flight-time limit lands at the take-off point instead |
| 0 | on headings and timers: the pattern drifts with the wind and ends wherever it ends |

**By position** (`FlightController::runGuidedCircuit`): to a point abeam the
landing point on the circuit side, downwind, a turn on a circle, and a final
on the centre line, every leg steered by the ground track, so wind bends none
of them.

**The runway** is the one it took off from, as the camera saw it: before the
take-off the plane stands with its **tail wheel on the runway's edge**, so that
edge is known (`tail_edge_m`, 0.65 m, from the main wheels back to it). The Pi
learns the rest on the roll and in the climb: direction, middle line, width,
far end ([vio.md](vio.md), "Runway recognition"). The landing follows that line,
not the way the plane happened to stand, and on the way in the camera corrects
the position.

**The touchdown** is aimed at the first metre behind the edge, and past it rather
than short: `land_aim_m` (1.6 m from the edge for the glide path; the wheels touch
about 0.6 m earlier) + a little more in gusts, + 0.35 m at the far edge. When no
picture has corrected the position on this approach it aims 3 m + 0.7 of the
position's uncertainty further in, up to a third of the runway. The final approach
is one curve (`landHeight`): a straight glide path, bent over its last
`land_round_s` (2 s) to the touchdown sink `land_sink_mps` (0.5 m/s). That is firm
on purpose: at 8.5 m/s a plane that skims in at 0.1 m/s lands 0.8 m further on
for every centimetre of height it is off, at 0.5 m/s only 0.17 m. (The planned
3 mm carbon legs reach their design stress at 0.57 m/s at 0.95 kg and 0.53 m/s at
1.1 kg; the worst simulated touchdown is 0.8. A plane near 1.1 kg or more should get the
4 mm glass rods.) The glide path is as steep as the plane sinks by itself at the
approach speed (from the drag learned in this flight, its weight and span), at
most `land_slope` (0.08). The speed comes down from `land_vapp` (1.2 VS) to
`land_vtd` (1.06 VS) on the way. With the edge still ahead the plane never sinks faster than
brings the wheels down 0.4 m behind it. Pitch follows the curve, the throttle holds the
speed, and an angle-of-attack limit keeps gusts from stalling it. The elevator's
gains rise as the speed falls: with the cruise gains the nose stayed 1.5° below
what was asked all through the round-out, the largest single cause of short and
long landings. The offset between compass and true direction of travel is learned
on the way in from the runway pictures, so a side wind no longer leaves the plane
beside the line.

**Which end**: the way it took off, unless more than 2 m/s blows from behind
**and** the far edge is known (seen by the camera, or `runway_length_m` set).
Then it lands from the other end, on that edge's first metres.

**Going round**: between 4 and 1.5 m up, within 45 m, it checks that it will
arrive on the line and the height curve, and that the camera has recognised the
runway in the last 6 s (when it learned one). If not it goes round again, as
often as the battery and the flight-time limit allow (events "going around:
..."); after that it lands at the best position it has. A runway that looks
like its surroundings cannot be recognised: the plane says so right after the
take-off ("camera cannot tell the runway from its surroundings") and lands by
position alone.

Simulator (the Pi's own code on rendered pictures, runway 20 x 3 m, random fields),
**where the wheels first touch**, metres past the runway's edge:

| Wind | flights | from – to | in the first metre | short of the edge | beside the middle, worst |
|---|---|---|---|---|---|
| none | 120 | 0.0 – 1.9 m | 59 | none | 1.3 m |
| 2 m/s, nearly ahead | 24 | 0.3 – 1.6 m | 12 | none | 0.9 m |
| 2 m/s across | 24 | 0.3 – 1.6 m | 14 | none | 2.2 m |
| 3 m/s ahead, gusty | 24 | 0.4 – 1.3 m | 15 | none | 1.2 m |
| 3 m/s from behind, lands from the far end | 24 | 0.7 – 1.7 m | 8 | none | 0.8 m |
| none, camera recognition off | 24 | −3.4 – 5.9 m | 5 | 6 | 5.7 m |

(Aimed 0.2–0.3 m shorter, four in five land in the first metre, but one in twenty-five
touches the grass before the edge. Not touching the grass comes first.)

(An earlier version of this table was wrong: it took the place where the flight
computer *noticed* the touchdown, about 1.5 m after the wheels first touched. By
that measure the landings looked fine while most were in front of the edge.)

Touchdown speed about 8.4 m/s, sink 0.5 m/s (worst 0.8). With reverse thrust the
plane then stops at most 15.5 m from the edge of a 20 m runway (80 landings in five
kinds of wind, none short): before the far end in every flight. **Without reverse thrust (`esc_3d 0`) it
rolls 40 m and more** on asphalt. In 2 m/s across, about half the flights end with
a wheel beside the 3 m wide path, up to 1 m; take a wider runway or a calmer day.

**Enter the real weight** (`mass_kg`). A plane 30 % heavier than it was told
touched down up to 4.7 m short; told the right weight, it hit the first metre
like the others.

**Side wind**: from 3 m/s straight across, the simulated plane swings up to 30° into
the wind at the start of the roll, more than its rudder can hold, and leaves a
narrow runway. The camera then sees one side of the runway only and cannot learn
it. Take off with less than 2.5 m/s across. The roll keeps the heading the plane was
lined up with when it was armed.

Other planes: 0.8 x and 1.3 x the mass (told), 12 landings each: in the first
metre in 19 of 24, one 0.02 m short. (Lift, drag, stability and thrust variants
were flown with the older landing; none crashed.)

It needs a position (VIO, or dead reckoning with radio ranges) known to 25 m;
otherwise it falls back to headings and timers (event "landing on headings
and timers"), and then **needs a large open field**.

Simulator, no pitot, wind 0-4 m/s from ±90°, dongle up to 57 m away, touchdown
against the take-off point:

| | off the centre line, median / 90 % / worst | along the runway |
|---|---|---|
| timed circuit | 47 / 156 / 168 m | −191 to 208 m |
| timed, after an orbit | 26 / 44 / 122 m | −64 to 56 m |
| **by position, circuit** (no camera) | 1.2 / 2.7 / 6.6 m | −11 to 22 m |
| **by position, after an orbit** (no camera) | 0.9 / 6.7 / 9.7 m | −16 to 27 m |

(12 flights a row for timed, 14 by position.) Without the camera's recognition
the landing is as good as the position estimate: a short runway then needs the
pilot.

## Landings

* **Approach**: with airspeed, pitch also holds VREF = 1.3 VS; below 3 m pitch
  gets twice the say in the sink rate. When the motor must stay off (gear-up
  landing, motor failure, glide-down), the approach glides instead: pitch
  holds `glide_speed_mps` (or `glide_pitch_deg` without airspeed) and no
  loop may start the motor.
* **Flare** starts at max(`flare_agl_m`, sink rate x `flare_tau_s`) and commands
  a sink rate of height / `flare_tau_s` (0.9 s): an exponential flare. The
  climb-rate loop runs at 4x gain there, starting from the attitude held, and a
  little power stays on until touchdown on normal landings (more if the speed
  falls below 1.2 VS). Motor-off landings keep the motor off.
* **Flare on the barometer alone** (no rangefinder reading, or a rangefinder
  that was rejected): the barometer can be half a metre or more off by the
  end of a flight, so the flare starts 0.6 m higher and only eases the sink
  to `baro_flare_sink_mps` (0.45 m/s), holding that until the wheels touch
  wherever the ground really is. Treat these landings as rough.
* **Rangefinder**: VL53L1X (0.04-1.3 m in sunlight) or TF-Luna (0.2-8 m); the
  flare starts near 0.9 m, inside either's range. 40 readings a second
  and stops above 6 m in the climb, cruise, search or orbit. It is ignored
  while it disagrees with the barometer by more than 3 m (until they agree
  within 2 m for 1 s; events "rangefinder disagrees with the barometer" /
  "agrees again") and when the sensor stops delivering new readings.
  Landing on ground 3 m higher or lower than the take-off point also trips
  the check; that landing then flares on the barometer.
* **Rangefinder blind zone** (TF-Luna < 0.2 m): the height is carried down by
  the climb rate instead of jumping to zero.
* **Touchdown** is declared at zero height, or low and no longer sinking - not at
  `touchdown_agl_m` while still descending. Without a rangefinder: below 0.5 m
  and the sink has stopped.
* **After touchdown** a nose-wheel plane lowers its nose over 1.5 s; a tail
  dragger (`tail_dragger 1`) holds its touchdown attitude + 2° (full up
  elevator at flying speed would lift it off again). "Stopped" means no
  rotation and no acceleration along the runway for 1.5 s, with the gravity
  part of the sitting pitch taken off.

### Glide range

All flight long, twice a second, the flight controller works out from its
height, speed, the wind and its glide ratio what it could reach with the motor
off, turns included, and shows it on the map. It acts on it when the motor
fails, on **Glide down**, on a failsafe landing and when the battery is
critical. It takes the first of these whose whole path (turn, straight, turn,
final) needs less height than it has:

1. the original runway, when the ground station knows where it is and the
   dongle is located;
2. this flight's take-off point, along the runway either way, else across it;
3. a spot 35 m to the side of the dongle, facing the wind (never at the
   dongle: someone may be standing there);
4. none: it circles down where it is, facing the wind for the last 14 m, and
   keeps looking for a place that comes into reach.

With height to spare it swings out to the side; the path is worked out again
five times a second until the last turn. `glide_ld` (9) is the glide ratio it
starts with, measured again in every glide; `glide_home` 0 switches all this
off (circling down only).

**Battery critical a little short of the range:** the motor still runs then,
so the plane flies on towards home for up to 20 s until a landing place is in
reach, and glides from there. Not when 20 s would not be enough, nor when the
voltage falls 0.45 V below `batt_crit_v`.

In the simulator: 192 motor-off glides from 25 and 40 m in 0 and 3 m/s of wind
without a crash. From 40 m nearly all reach a landing place, from 25 m most in
calm air and a third to a half in 3 m/s. Touchdown is mostly within 10 m of the
line, with single misses beyond 50 m. Of 22 critical batteries on 22 fields
all landed unharmed, most within 60 m of the take-off point (before the 20 s
were added, 2 of 10 flew into trees).

### Landing direction

The plane lands on the take-off heading, or on its reciprocal when the wind
estimate shows more than 2 m/s of tailwind on the take-off heading (event
"landing the other way: tailwind on the take-off heading"). The choice is
made once, when the landing circuit starts, and the circuit, approach and
roll-out all use it. Without a wind estimate (no VIO, no ranges) it lands on
the take-off heading. Take off into the wind or across it: the landing then
never has more than a crosswind. **Both ends of the runway must be clear of
trees**, since it may land from either.

Across the runway keep the wind below about **3 m/s**: in the browser
simulator the plane weathervanes 30° at 3 m/s and 16 of 40 take-offs at 4 m/s
were aborted ("veering off the runway"). Steering harder does not help: the
tail wheel slides.

### On the ground (tail dragger, short grass)

* **Arming**: the rudder/tail wheel holds the heading the plane had when
  armed; the take-off roll starts from wherever it points then, if that is
  within 35° of the take-off heading.
* **Wings level on the ground** (arming, take-off roll before rotation,
  roll-out, taxi): if a gust tilts the plane more than 1.5°, the ailerons
  push the low wing back up. While armed and waiting, a tail lifted more
  than 2° gets up elevator to hold it down.
* **Flare**: the rudder holds the landing heading (not the turn rate) so the
  wheels touch pointing down the strip.
* **Roll-out**:
  * ailerons into the wind (with a wind estimate): a quarter of full
    deflection per m/s of crosswind, at most half (reached at 2 m/s);
  * elevator, once below 3/4 of the rotate speed: full up (tail wheel
    pressed down) while the air still flows over the tail from the front,
    i.e. ground speed more than 1 m/s above the tailwind component; 0.6
    forward once the tailwind is faster than the ground speed (up elevator
    would lift the tail over); neutral in between. Without a wind estimate:
    full up above 3 m/s ground speed, neutral below. Changes take 0.5 s;
  * the tail wheel steers for the landing heading; if it is at full
    deflection and the error keeps growing for 0.4 s (the plane is
    weathervaning) it lets the plane turn and holds the new heading
    instead of fighting it.

Simulator results (`sim/landing_wind.py`, the orbit mission, 0–4 m/s from 12
directions, 3 seeds; take-offs into or across the wind): 75 of 75 landings
without a wingtip, nose or propeller strike. With the wind swinging round
180° mid-flight (a tailwind on the take-off heading): 72 of 72 with VIO.
Without VIO but with the dongle (the default build): 75 of 75, because the
ranges give a wind estimate. With neither, 12 of 75 end in a propeller strike
(nosed over at about 3.6 m/s, the reciprocal not chosen): land into the wind
by hand then.

**Bounces.** Back above 0.3 m after touching down, the plane flares again (up
to three times) instead of holding its roll-out attitude until it stalls.
**Glide-downs** turn into the wind for the last 14 m when the wind is known.

Results in the simulator (the v1 airframe, 1.0-1.25 kg, `sim/regression.py`):
touchdown sink 0.0-0.2 m/s on landings by headings and timers, 0.5 by position, 0.42 m/s on the gear-up belly
landing - inside the carbon legs' 0.6 m/s.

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
is also shut down and switched off after `pi_off_s` (120 s) of idle
(10 minutes, `pi_hold_s`, after a mission is chosen), and back on when a
mission is chosen, on `prepare`, or as soon as
idle ends; it needs about 40 s to boot and start streaming.

In flight the rangefinder ranges at 40 Hz near the ground; a VL53L1X is **stopped**
above 6 m while climbing, cruising, searching or circling (it reads nothing that high
and draws 15-20 mA while ranging). It starts again below 5 m or as soon as
the approach begins, well before the flare; if it then delivers nothing
within a second, the usual rangefinder fault is raised and the flare uses
the barometer. See [performance.md](performance.md).
