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
  flights. The distance measured before take-off and the ranges of the climb leave two
  places, one on either side of the path. Once a turn has ruled one out (nine tenths of
  the weight for 2 s) the plan begins, on the camera's navigation, before the dongle is
  located exactly; the first point or two may then be passed 5-15 m off. After the climb the plane searches (`ftm_acquire_s`), at the height of
  the first point if that is above `target_alt_m`. **Not found: it lands without
  flying the plan.**
* **The shortest way through all the points** (`core/plan_path.cpp`). The plane
  cannot turn on the spot, so between two points the shortest way is a turn, a
  straight line and a turn (or three turns); in which direction to pass each point
  is chosen so that the whole plan comes out shortest. The turns are planned for
  `plan_bank_deg` (40) with half the wind added to the speed: radius 17 m in still
  air, 23 m at 4 m/s, so in wind the way is longer than the map shows.
* **Round the no-fly areas and inside the geofence.** Ways that lead there count as
  far longer, so the next best is taken: a turn to the other side, a loop round the
  point, or past either end of the area. The margin is `nofly_margin_m` + 2 m, and
  12 m more by 180 m from the dongle, where only the camera holds the position.
* **Pass within** (0-20 m, 0 to start with): the path may pass a point that far
  inside its corner where that is shorter. The first and last point are flown over.
* **Only where no way is clear, not even a loop**, it turns inside the corner. The page
  says which point and by how much it is missed.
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
buildings that are not drawn** as no-fly areas ([no-fly.md](no-fly.md)).

## Results (simulators)

JSBSim, dongle 0-60 m from the runway, wind up to 3 m/s, 24 flights of four points or
circles: all flown and landed, circles held within a metre or two. A zigzag of eight
points with turns of 78-174 deg in the browser simulator, 10 flights: points passed at 2.6 m
on average, 10 m at most (0-30 m, 13 m on average, when corners were cut), for 13 % more way
in still air and up to 30 % in 3 m/s of wind. What is left is mostly the navigation's own error. `tests/test_plan.js`, regression
scenarios `plan_*`.

## Trees and buildings that are not drawn

* **Automatic avoidance is on during a plan** (setting `plan_auto_avoid`; the box on
  the camera page switches it off until the plan is over). The camera's detector runs
  on the ground station, so it needs the link and the video.
* **What the camera saw is remembered** by its place from the dongle (`seen.js`) and
  suggested under the no-fly areas after the flight. Added as areas, the plane goes
  round them by itself, without camera or link. The same tree may be listed twice when
  the position was off, and now and then a patch of ground: look before adding.

The user's plan of 25 Dec (ten points, two areas, a 10 m tree on a leg flown at 10 m) in
the browser simulator, 32 flights without avoidance: point 8 passed at 0-5 m (33 m
before), no area entered after the dongle was located (13 of 20 before), one grazed by
1 m before it was (5 of 20). The tree was hit once; with avoidance or as an area it is
passed at 14 m or more.
