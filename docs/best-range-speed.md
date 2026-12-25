# Best range speed, found by the plane itself

The plane learns how fast it flies and what each speed costs, and flies the
speed that goes farthest on the battery. No pitot is needed: it uses the
camera navigation, the wing and the current sensor. Code:
`core/eco_speed.{h,cpp}`. **Everything below is from the simulator; none of
it has flown.**

## What it does

| | Fixed throttle (`eco 0`) | Tuned, first flight | Tuned, plane already knows itself |
|---|---|---|---|
| Calm: energy per metre while searching and circling | 3.53 J | 2.60 J | 2.50 J |
| 3 m/s wind, gusty | 3.55 J | 2.77 J | 2.67 J |
| 4 m/s wind, gusty | 3.29 J | 2.57 J | 2.51 J |
| Flies the tuned speed from | – | 17 s after the climb | 7 s after the climb |
| Slowest moment, × stall speed in the bank flown | 1.60 | 1.21 | 1.23 |

12 flights each, 1.1 kg, no pitot, electronics (4.5 W) included. Steady
circling in calm air: 54.7 W at 15.4 m/s before, 25.7 W at 10.4 m/s now.

**The stall margin decides, not the curve.** The best range speed of the
simulated plane is about 8.5 m/s; 1.3 × its stall speed is 9.7 m/s level and
more in a bank. So in calm air it flies the slowest speed allowed. Into a
wind the best speed is higher and the curve decides.

## How

1. **Airspeed.** Two estimates, each weighed by how good it is: the
   navigation's (camera, wind, thrust and drag), and the wing's own. The nose
   angle less the climb angle gives the lift coefficient, and with the load on
   the wing that gives the speed. The two numbers this needs (nose angle at no
   lift, degrees per lift coefficient) are learned in level flight, from 12 s
   after the climb. A pitot, when fitted, replaces both estimates.
2. **Power.** `P = p0 + p1·v³ + p2·n²/v` (electronics, drag of the shape, drag
   of the lift; n = load in a turn), fitted all flight long to the measured
   battery power in steady 4 s pieces. Three times on a first flight, once on
   later ones, it flies 1.5 m/s faster for 14 s to see the curve's shape.
3. **Speed.** Least energy per metre **over the ground**: faster into the wind,
   slower with it (straight legs only; round a circle the wind cancels).
   `cruise_obj 1` asks for the longest time in the air instead.
4. **Floor.** Never aims below `eco_margin` (1.3) × the stall speed in the bank
   flown or asked for, whichever is steeper, with more on top in gusts and
   while the airspeed is less certain. It rises at once with the bank.
5. **Throttle.** What drag and climb need at that speed and bank, corrected by
   the speed error.

Used in the search, circling, flying home after a lost link, flight-plan legs
(*slow* legs fly the floor, *fast* ones as before) and the calibration sweep.
Not in the climb, the landing circuit or the approach.

### Protection

* Slower than 1.12 × stall for a quarter of a second: climb power and at most
  20° of bank until it is back at 1.25 (`slow for this bank` event).
* Airspeed not known to about 1 m/s, or **no camera and no pitot for 5 s**:
  back to the fixed throttle. Without the camera the pitch angle itself is too
  poor to read the lift from: before this rule one of four test flights hit the ground.
* A dead motor is recognised at this low throttle too (above 0.33 while the
  propeller must be pulling; it used to need more than half throttle).
* Low battery, motor trouble, gliding, avoiding something: fixed behaviour as
  before.

### Fixed throttle in a turn

While the speed is not trusted, circling uses `thr_cruise` plus an extra that
depends on the bank: none in level flight, 0.02 at 20°, 0.05 at 30°, at most
0.08. (Before: always 0.05.)

## What the plane keeps

The five learned numbers are saved after disarming, under their own keys
(new settings and `defaults` leave them alone), and loaded at power-up. A
changed `mass_kg` is allowed for. After another propeller, motor, wing or
board position: console `eco reset`, or *Forget what it learned* on the
ground station's Navigation page. `eco` shows them.

A dedicated flight (mission 5, `cal_mask 16`) finds the speed fastest: see
[inflight-calibration.md](inflight-calibration.md).

| Parameter | Default | |
|---|---|---|
| `eco` | 1 | 0 = fixed throttle |
| `eco_margin` | 1.3 | slowest speed, × the stall speed in the bank |
| `cruise_obj` | 0 | 0 = distance, 1 = time in the air |

`cl_max`, `wing_area_m2` and `mass_kg` set the stall speed, so they matter
most. Told 1.1 kg at 1.25 kg, the slowest moment was 1.17 × stall. With that,
a nose angle 2° wrong and thrust 25 % too high all at once: 1.11.

## What the margin does not cover

Flying slower leaves less room for a sharp gust. 1.3 × stall is 2–3 m/s above
it: a sudden tailwind gust larger than that stalls the wing for a moment. In
the simulator the wind was turned round in one instant (5 m/s of airspeed
gone at once); the plane recovered each time, from 8 m up. On gusty days
raise `eco_margin` (1.5 costs about 8 % more energy per metre) or set `eco 0`.

It also leaves less to glide with: 10 instead of 12–15 m/s is 3–6 m of height
less when the motor stops.

## Faults found on the way

* **The navigation's airspeed was 1–3 m/s low in wind**, for minutes, whatever
  the throttle. Camera speeds come 20 times a second and each was counted as
  independent evidence, so gusts pushed the camera's *scale* up to 50 % off
  while the filter was sure of it to 1 %; the drag it learned (15 s) followed.
  Now the camera's speed counts for less (its figure × 3), does not move the
  scale (climbs and dongle ranges do), and the drag is learned over 30 s. The
  wind may change faster (0.16 instead of 0.08 m/s per √s).
  60 gusty landings each: navigation error median 29 → 14 m, worst 69 → 21 m;
  touchdown off the centre line median 7.3 → 2.1 m, worst 34.5 → 7.7 m.
  The filter also claimed half its real position error; the claim is realistic
  now, so the limits that use it went up: guided landing, flight plans and
  no-fly areas 25 → 35 m, `vio_max_pos_sd_m` 30 → 45 m.
* **Gusts bent the pitch angle.** The attitude filter takes the plane speeding
  up out of the accelerometer; a gust or the camera coming back changes only
  the *estimated* airspeed. The change is now limited to what thrust and drag
  allow, ± 0.8 m/s². Worst pitch error per flight, median: 11.5° → 2.0°.
* **The calibration racetrack drifted away** with the wind (900 m in four
  minutes at 4 m/s): it held headings. With a position it now follows two
  lanes over the ground and stays within 300 m.
* **The simulated battery** now drains by a real motor's current (from the
  propeller's speed and torque), not by throttle alone.

## Tests

`tests/test_main.cpp` (`testEcoSpeed`, `testSpeedSweepWithoutPitot`,
`testAccelHint`) and the `eco_*` scenarios of `sim/regression.py`, which fail
if the tuned speed comes too near the stall or saves too little.

## On the real plane

1. `mass_kg` from a scale, `cl_max` from the stall test of the
   [flight test plan](flight-test-plan.md). Until then fly with `eco 0`.
2. INA226 current checked against a multimeter: without it the power curve is
   the plane's data only, and only the airspeed is learned.
3. First tuned flight with `eco_margin 1.5`, 20 m up, hand on the switch.
4. Then 1.3, and compare the energy per metre in the log.
