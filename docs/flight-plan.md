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
* On the line between two points; corners between points it only passes are cut
  by as much as the turn needs (up to 40 m before the point). The last point and
  one before a circle are flown over.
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

`plan new N ROUNDS`, `plan I DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s)` for each
point, `plan ok CHECKSUM` (CRC-16 over all numbers). The plane takes a plan only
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
circles: all flown and landed. Points passed within 0-25 m (corners cut), heights
within 5 m, circles held within a metre or two. `tests/test_plan.js`, regression
scenarios `plan_*`.
