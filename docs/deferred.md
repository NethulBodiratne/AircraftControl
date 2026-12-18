# Held for later

Work that was planned and agreed, then deliberately put off, with the
decisions already made so nothing has to be asked again. Newest first.

## Switch the flight computer to an ESP32-S3-DevKitC-1 (N16R8)

**Decided:** the plane moves from the Arduino Nano ESP32 to the
ESP32-S3-DevKitC-1 with the ESP32-S3-WROOM-1-N16R8 module (printed PCB
antenna, 16 MB flash, 8 MB octal PSRAM). A simple PCB antenna for now; an
external antenna (WROOM-1U) may come once the plane flies well.

**When:** after stage 1 (lag measurement, range rings), as a pin map put to
the owner for approval before the docs and the firmware's board profile
change.

**Known so far:**
* The board brings out 36 GPIOs. Not for general use: GPIO35–37 (octal
  PSRAM), GPIO19/20 (native USB), GPIO43/44 (the USB-to-serial port),
  GPIO38 or GPIO48 (the RGB LED: v1.1 boards use 38, v1.0 boards 48, and
  clones can be either), GPIO0/3/45/46 (strapping; 0 is the BOOT button).
  That leaves 23 clean GPIOs for the project's 22 signals.
* Every GPIO can take any peripheral (PWM, SPI, I2C, UART) through the
  GPIO matrix. The gear-servo potentiometer must use an ADC1 pin
  (GPIO1–10): ADC2 cannot be read while Wi-Fi is on.
* Power: the DevKitC-1 wants 5 V on its 5V pin (it has its own 3.3 V
  regulator). The Nano took the 3S pack directly, so the plane needs a 5 V
  BEC or buck converter.
* A GPS later needs a UART: GPIO43/44 if the console moves to native USB.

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
* **The browser simulator's tests are random** (no fixed seed): the old code
  also fails one test in about two runs of five (cruise-speed sweep spinner
  strike, range rings); the new code about one in three (those, plus once
  dead reckoning and once the gear cycle's spinner strike). Seed them.
* **Out of FTM reach in the search's first seconds**: when the climb heads
  away from a far dongle (ring 120–150 m with a 150 m reach) the search starts
  beyond reach and needs 10–20 s to get back (you chose to keep the climb
  straight). It is most of the 8 % mean out-of-reach time; 30–55 % of such a
  search.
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
