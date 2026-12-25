# Held for later

Work that was planned and agreed, then deliberately put off, with the
decisions already made so nothing has to be asked again. Newest first.

## Propeller strikes on the roll-out in a gusty tailwind

Found while looking for a test flight for the camera navigation: `--mission circuit
--vio --wind 3 --wind-dir 140 --turbulence 1`, 40 seeds: 4 end with the propeller
touching the ground after the landing (3 with the version before, so not new).
None of 16 with 2 m/s from ahead. Not looked into yet.

## Obstacle detector: what is left

The network runs ([obstacle-detection.md](obstacle-detection.md)). Left: training it
with pictures from this plane; trying it on a real GPU and NPU; rising ground;
wires and thin poles.

## Runway recognition: what is left

Built and tested in the simulator ([ground-station.md](ground-station.md), "The
original runway"). Open:

* Everything has been seen by a simulated camera only. The thresholds in
  `runway.js` need real footage of the field; record the first flights.
* The plane finds the runway it took off from by itself ([vio.md](vio.md),
  "Runway recognition"). The ground station's recognition of the session's
  original runway still needs live video.
* The plane's own recognition needs a runway that differs in brightness from its
  surroundings. Colour, or the pattern of plain grass, could widen that.
* The time a comparison takes on the Pi Zero 2 W is estimated, not measured.
* A strip seen without a match (the fallback) fires rarely and always asks the
  pilot.

## Fields, friction and glides: what is left

* **Friction figures are estimates** ([simulation.md](simulation.md)). Measure
  the real wheels on the real runway, then set `runway_mu` and the simulators'
  table (`field.js`, `sil.py`).
* The PC simulator's ground is flat; hills, buildings and trees exist in the
  browser simulator only.
* **Low circuits are not checked against the ground**: at the default 8 m, 2 of
  120 simulated flights over the new fields were blown into a building or tree
  in 3 m/s of wind with automatic avoidance off (none at 25 m).
* **Landing before the dongle is located, wind turned, no pitot**: 1 of 80
  landings ended about 100 m off (the regression allows one in nine).

## Antenna pattern of the plane's module

The ESP32-S3-WROOM-1's measured 3D pattern is in the OTA antenna report
filed with its FCC certification (TA Technology report Y2102A0260-T3,
"ESP-ANT B", Annex A 3-D pattern plots; https://fcc.report/FCC-ID/YJFV3/6479940.pdf),
as plots only. The module's certified PCB-antenna gain is 3.26 dBi (CE
certificate). The workspace that wrote this could not open it, so the claim that
the module is strongest off its flat faces has not been checked. The ground
rotation test (radio-link.md) gives the real pattern on the plane anyway;
the simulator's antenna pattern model (stage 2) starts generic and takes
that measurement when it exists.

## Overconfidence far from home

After hard manoeuvres without a pitot the estimate can be 100+ m off while
claiming ±15 m (radio-link.md, "Overconfidence far from home"). The
experiment `nav_exp` (1 = distrust the airspeed model while manoeuvring)
helps but does not cure it and stays off by default. A better fix is still
to be found.

## Found while testing, not yet looked at

* (Fixed since: the covariance runaway; see radio-link.md. Roll-out wingtip
  strikes: none in 140 cold-start flights now, see takeoff-landing.md.
  Being worked on: dongle never located, the 40 MHz test.)
* **Map frame without VIO.** After a lock the plane's uncertainty reads
  ~17 m, which matches its error relative to the dongle, but its position
  in take-off coordinates can be ~60 m off (no_vio seed 2). The ground
  station centres the map on this flight's take-off, so the take-off point
  and the track could be drawn ~60 m off with no warning. Look at what the
  map should show (or warn) without VIO.
* (Fixed: a barometer failing while a pilot flies hard. The height from the
  pitot barometer took off the dynamic pressure of the moment it failed: lost
  at 18 m/s and gliding at 10, it read 13 m too high, the rangefinder was
  called wrong, and the plane circled into the ground. The dynamic pressure
  now follows the navigation's airspeed, corrected whenever the rangefinder
  sees the ground. 140 such flights: 104 crashes before, 2 now, both without
  the pitot barometer, so without any height source but the rangefinder.)
* **CI and local results differ** for some seeds (vio_dropout seeds 2 and 3;
  1, 4 and 5 match), repeatably on each machine: likely floating-point
  differences in the compiled simulator. Relying on the 5-flight median.
* **Radio-range fence without a position**: hand-flown without the camera,
  the hand-off orbit can drift out of the fence, be brought back and drift out
  again until the flight-time limit (8 of 32 seeds on 25 Dec, 2 of 32 with the
  corrected FTM noise). An earlier fix made it rarer, not gone. The regression
  asks for 6 of 8 flights to finish.
* **The browser simulator's tests** now fly fixed noise (Dec 19; `SEED=n`
  for another set), so CI no longer fails at random. The rare failures are
  still there on other seeds, 9 of seeds 1-24: gliding down into a tree (3, 4,
  7, 8, 14, 17), the avoidance circuit not landed in time (11), the simple
  magnetometer filter's heading just over its 20° limit (16, 24).
* **Out of FTM reach in the search's first seconds** (partly fixed): when
  the climb heads away from a far dongle (ring 120–150 m with a 150 m reach)
  the climb now hands over to the search from 5 m up once past 80 % of reach.
  Flights with the dongle 120 m+ out spend 17 % of the search/orbit beyond
  reach instead of 26 % (median 23 → 16 %). The ground roll and the climb
  below 5 m still carry the plane out; a pre-flight warning when the ground
  ring is near the reach was considered and not added.
* **No-VIO cold starts lock later** with the search (median 34 → 42 s on
  flights both versions locate), although more of them lock.
* **No-VIO recovery from far out** is weak (flyaway test: 118–399 m over six
  seeds; old code up to 528 m): dead reckoning with only range bounds cannot
  find the bearing.
* Cold starts at 20 flights per scenario (`python3 sim/coldstart.py --flights
  20 --no-baseline`, Dec 22): 6 of 160 fail, none crashes.
* **Hand-flown, then link lost**: the dongle is located in only 10 of 20.

* **40 MHz parked (Dec 19)**: `radio_bw` now defaults to 0 (20 MHz only). The
  code stays (set `radio_bw` 1 or 2 to try it). Before turning it back on, fix
  the issues in the power and radio-link audit: the `$BW` request lost in
  batched UDP, per-width statistics that never reset, and the dongle's
  untracked fall-back to 20 MHz (the FTM spread no longer includes the plane's
  motion, and failed sessions count against the right width, Dec 25);
  then run the bench switching and 40 MHz jitter tests.

## Roll gain and the navigation (Dec 25)

`roll_kp` went from 1.2 to 1.6, not to the 2.5 that rolls fastest: in the simulator the
largest position error of a flight without the dongle grows with the gain (31, 35, 48, 55 m
at 1.2, 1.6, 2.0, 2.5; 48 flights each) and landings after a wind shift miss more often.
Why is not known. Set it on the real plane with the in-flight calibration.

A plan flight that comes out of the search right beside a no-fly area can still clip it
(browser simulator: 1 of 45 flights, 4 m; the same flight did before the new path).

## Navigation in turned wind (Dec 25)

After the wind turns round in flight, 1 landing in 30 still ends more than 22 m beside or 45 m
along from where it should (120 flights; the same before the filter was corrected). In one of
them the position was up to 165 m off during the flight. Not looked into yet.

During an obstacle avoidance (8 s) the plane does not watch the no-fly areas. The ground
station does not send it towards one it knows of, if another way is open.
