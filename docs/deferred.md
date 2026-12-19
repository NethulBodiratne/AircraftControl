# Held for later

Work that was planned and agreed, then deliberately put off, with the
decisions already made so nothing has to be asked again. Newest first.

## Runway recognition for consecutive flights

**Decided:**
* The ground station keeps a session reference (the plane stays cold
  every flight): taken automatically at the session's first take-off, with
  a button to take it again. It holds a frame of the plane's video and,
  once the dongle is located, the take-off point relative to the dongle.
* At arming the ground station matches the plane's video against the
  reference: on the runway / not / unsure. Without video (radio-only
  link): "unknown" until the dongle is located.
* Map centred on this flight's take-off point; the runway drawn at its
  true place once known, not before.
* Landing: a setting, "original runway" or "this flight's take-off point".
  For the original runway the plane heads towards the dongle while the
  ground station looks for the runway in the video (reference match first,
  generic runway detection as a fallback). A setting chooses whether the
  pilot confirms on the ground station or it lands by itself. With no
  video it orbits near the dongle and waits for the pilot.
* Recognition runs on the ground station first; onto the plane later once
  it works.

**Why held:** the image recognition is the largest piece; the rest of the
navigation work comes first.

**Tests agreed:** five consecutive simulated flights without carrying the
plane back, the runway shown within 10 m of the truth after the lock; the
match says "not on the runway" from more than 30 m and "on the runway"
within 5 m (simulated camera frames); landing on the recognised runway
with and without confirmation; with video off, it orbits and waits.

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

## The estimated track is rotated against true north

`tools/measure_lag.js` and a rotation fit show the estimated track rotated
0.7–2.5° about the take-off point (a heading-reference bias, not a time
lag): about 6 m at 170 m out. Nothing measured relative to the dongle is
affected (the located dongle sits in the same frame). Left for now by the
owner's choice; likely sources to test first are the compass-calibration
residual and VIO's frame alignment.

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
* **Tailwind landing without VIO**: 12 of 72 reversed-wind landings nosed
  over (propeller strike, abrupt flip at ~3.6 m/s); gone with rolling
  friction 0.05, so partly the grass model. No wind estimate, so the
  reciprocal is not chosen.
* **CI and local results differ** for some seeds (vio_dropout seeds 2 and 3;
  1, 4 and 5 match), repeatably on each machine: likely floating-point
  differences in the compiled simulator. Relying on the 5-flight median.
* (Fixed since: fence_radio_range looping out of the fence and back - the
  hand-off orbit's homing now ends for good once home, then it circles.)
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
* The browser simulator's "best cruise speed sweep" test once nosed over on
  landing in CI (spinner hit at 4.2 m/s); 6 local runs and a CI rerun
  passed. Unseeded randomness; look at it with the roll-out work.
* At 20 flights per scenario (CI flies one), the cold-start suite fails 40
  of 140 flights with today's code, before any change from this round:
  13 never located (allowed in some scenarios, not in others), 12 located
  more than the allowed error off, 11 times "40 MHz worse" switched width
  more than twice, 4 crashes (three wingtip strikes about 80 s into the
  orbit mission in `multipath` and `bw40_ftm_worse`, one propeller strike
  with the random pilot). `python3 sim/coldstart.py --flights 20
  --no-baseline` reproduces it.

* **40 MHz parked (Dec 19)**: `radio_bw` now defaults to 0 (20 MHz only). The
  code stays (set `radio_bw` 1 or 2 to try it). Before turning it back on, fix
  the issues in the power and radio-link audit: the `$BW` request lost in
  batched UDP, the FTM spread that includes the plane's motion, per-width
  statistics that never reset, and the dongle's untracked fall-back to 20 MHz;
  then run the bench switching and 40 MHz jitter tests.
