# Flight plans (mission 6)

Points round the ground dongle, entered on the ground station before the flight:
Developer -> Flight plan. The plane takes off, finds the dongle, flies the points
and lands. Only flown in the simulators so far.

## A point

As on a VOR/DME:

| | |
|---|---|
| Distance | straight line to the dongle's antenna, m (at height the way over the ground is shorter; the page and the plane both work that out) |
| Angle | magnetic. Either the **radial from the dongle** (090 = east of it) or the **bearing to the dongle** (090 = west of it): a switch on the page. The plane is always sent radials |
| Height | above the take-off ground. The barometer holds it; the rangefinder corrects it in the last metre or so, as in every flight. 3 m to `max_alt_m` - 1 |
| Speed to it | slow, normal, fast: `thr_cruise` - 0.05, + 0, + 0.15 (with a pitot 0.9, 1, 1.25 x `cruise_speed_mps`) |
| At the point | fly past, or circle round it: right or left, 30-200 m radius, turns or seconds |

Up to 24 points, the list flown 1 to 20 times.

## How it is flown (`core/plan_flight.cpp`)

* **The dongle first.** Nothing about its place is carried over from earlier
  flights. After the climb the plane searches (`ftm_acquire_s`), at the height of
  the first point if that is above `target_alt_m`. **Not found: it lands without
  flying the plan.**
* **The shortest way through all the points** (`core/plan_path.cpp`). The plane
  cannot turn on the spot, so between two points the shortest way is a turn, a
  straight line and a turn (or three turns); in which direction to pass each point
  is chosen so that the whole plan comes out shortest. Round a sharp corner it
  swings wide on both sides: about 8 m at 90 deg, 14 m at 120 deg. The turns are
  planned for 28 deg of bank with half the wind added to the speed (radius 28 m in
  still air, 40 m at 3-4 m/s), so in wind the way is longer than the map shows.
* **Pass within** (0-20 m, 0 to start with): the path may pass a point that far
  inside its corner where that is shorter. The first and last point are flown over.
* **A swing that would lead into a no-fly area or within 5 m of the geofence**: the
  plane turns inside that corner instead, up to 40 m before the point. The page
  says which point and by how much it is missed. Where the legs are too short even
  for that, the page says so and the plane goes round the area.
* More than 12 m beside the path (gust, going round an area): a new path from there.
* Up at once, down along the leg. More throttle while climbing.
* After a circle it goes on round, at most one turn, until it points to the next one.
* Then the usual landing on the runway it took off from, first down to the circling height.

| What happens | What it does |
|---|---|
| A point past 80 % of `ftm_reach_m` (120 m) | allowed, the page warns: only the camera holds the position there. Without camera navigation for 3 s it leaves the point out |
| Position worse than 25 m for 5 s | ends the plan, lands |
| Place of the dongle doubted | flies on with the last one, ends the plan after 30 s |
| Battery low, or `max_flight_s` | ends the plan, lands |
| A point not reached in time (wind) | leaves it out |
| Pilot takes over, geofence, failures | the plan is over; everything else as in any flight |
| Radio link lost | **flies on and lands by itself**, as every mission does |

It needs a calibrated compass (the angles mean nothing without one) and FTM
ranging; arming is refused without them, or without a plan.

## Loading

`plan new N ROUNDS` or `plan new N ROUNDS/NEAR`, `plan I DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s)` for each
point, `plan ok CHECKSUM` (CRC-16 over all numbers; NEAR counts only if it is not 0). The plane takes a plan only
whole, with the right checksum, within its own limits, and disarmed. It keeps it
until it is switched off. The page sends it step by step, each after the plane
has shown the one before (telemetry `FPL`), and selects mission 6.

Saved plans are kept with the ground station's settings on that computer
(`ground/settings.json`), or in the browser on the hosted page; Export makes a file.

## What the page checks

Refused: missing numbers, too low or too high, closer to the dongle than it is
high, circles outside 30-200 m, outside `fence_range_m`. Pointed out: past the
ranging, passing over the ground station (15 m), small circles, longer than the
flight-time limit, legs through a no-fly area. **It knows nothing about trees and
buildings you have not drawn** as no-fly areas ([no-fly.md](no-fly.md)).

## Results (simulators)

JSBSim, dongle 0-60 m from the runway, wind up to 3 m/s, 24 flights of four points or
circles: all flown and landed, circles held within a metre or two. A zigzag of eight
points with turns of 78-174 deg in the browser simulator, 10 flights: points passed at 2.6 m
on average, 10 m at most (0-30 m, 13 m on average, when corners were cut), for 13 % more way
in still air and up to 30 % in 3 m/s of wind. What is left is mostly the navigation's own error. `tests/test_plan.js`, regression
scenarios `plan_*`.
