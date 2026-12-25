# Radio link to the ground dongle, radio ranging and link loss

This page covers the long-range link to the ground station through an ESP32
"dongle", how the plane measures its distance to it (FTM and signal
strength), how it finds where the dongle is on every flight, the 20/40 MHz
channel width, how those ranges and a thrust–drag airspeed model keep the
navigation going without a pitot tube, and what the plane does when the link
is lost while someone is flying it by hand.

Three rules hold throughout:

* **Cold start every flight.** Nothing is carried from one flight to the
  next: no landing position, no earlier lock on the dongle, no FTM or VIO
  left running between flights. Every arming (and every power-up) starts
  fresh.
* **One ground station.** At most the one dongle on the laptop: no second
  dongle, no beacons.
* **No prior map.** No saved dongle coordinates, earlier tracks,
  fingerprints or maps: only the take-off point and what is measured during
  the flight.

Status: the decision logic (link tiers, FTM choice, navigation updates, the
link-loss phase) is written, unit-tested and flown in the simulator. The
radio code on the ESP32s (`firmware/Dongle`, `src/dongle_link.cpp`) compiles
in CI but has **not run on hardware yet**: the bench test below comes first,
and several numbers here are assumptions it has to confirm.

## Hardware

| Part | Where | Notes |
|---|---|---|
| Plane ESP32-S3 (DevKitC-1; the Nano ESP32 and XIAO ESP32S3 work too) | plane | Already the flight controller. FTM needs an S2, S3, C3 or C6; the classic ESP32 builds the RSSI-only variant. |
| Ground dongle: a second ESP32-S3 (e.g. XIAO ESP32S3 with an external antenna) | laptop USB | Powered by the laptop, not the plane. Runs `firmware/Dongle`. |

The laptop only reads a serial port: no driver, no extra process, so object
detection and the rest of the ground software are not slowed. The dongle
uses none of the laptop's Wi-Fi.

## How the link works

* The dongle is a Wi-Fi access point **AircraftControl-GS** on a fixed
  channel (6), with long-range (LR) mode allowed and the FTM responder on.
* The plane (`TELEM_UART 2`, `GS_DONGLE 1`: the default on the v1 boards) joins it as a station on that
  channel and sends its normal UDP telemetry; the dongle writes the lines to
  its USB serial port, and the ground station opens that port like a USB
  link. Lines from the ground station go back the same way.
* Near the edge of range the plane switches its station to **LR-only**
  (Espressif's long-range PHY, 250/500 kbit/s); while it is re-joining, or
  when it cannot join, the frames that are due go over **ESP-NOW** broadcast
  on the same channel, and the dongle forwards ESP-NOW frames from the
  ground station when the plane is not joined.

Espressif's own long-range ESP-NOW test (open field, PCB antennas) measured
latency under about 25 ms out to 900 m, about 100 kbit/s at 150 m falling to
about 10 kbit/s at 900 m, nearly all packets to 450 m and about 40 % at
900 m. The plane's slim telemetry needs about 2 kbit/s.

### Link tiers

`radio::LinkQuality` grades the link every cycle from the median signal of
the ground frames (15 samples, about 1.5 s) and the heartbeat loss (from the
heartbeat sequence numbers, 2 s windows):

| Tier | When | Telemetry | FTM |
|---|---|---|---|
| GOOD | signal ≥ −75 dBm and loss ≤ 10 % | normal profile | adaptive, full budget |
| WEAK | below −75 dBm or loss > 10 % | radio profile if the base was USB | ≤ 1 % airtime |
| SLIM | below −85 dBm or loss > 35 % | slim profile (SYS, ATT, ALT, NAV, LNK) | paused |
| LOST | nothing heard for 1 s | slim profile | paused |

A worse tier applies at once; a better one must hold for 3 s. Long-range
mode switches on after 2 s at SLIM or worse, off after 5 s of GOOD. The
`LNK` message (1 Hz) reports all of this; the ground station shows it on the
*Link* screen and in the *Health* list.

## FTM ranging

FTM (802.11mc fine timing measurement) times frames between the plane
(initiator) and the dongle (responder) and gives a distance. A **session** is
one measurement: 16–64 frames sent in 4 or 8 bursts, one burst every
`burst_period` (in units of 100 ms), so a session lasts 0.8–8 s. The plane
decides the frame count and burst period **before every session**, so
roughly every 1–2 s in flight and never more than once per session.

`radio::FtmController` chooses from what the navigation needs, the link and
the battery:

* **Pause** when `ftm_mode` is 0, not joined, the tier is SLIM or LOST, in
  long-range mode, or after three failed sessions (5 s back-off).
* **Period**: 200 ms when the position is needed (dead reckoning or a large
  uncertainty); 500 ms when VIO tracks and the position is good; 1000 ms
  nearly overhead (the range then says little about position) and on the
  ground.
* **Frames**: 32 normally; 64 when sessions come back poor (under 60 %
  valid frames, or more than 3 m spread); 16 when little is needed. Then the
  most frames that fit the airtime budget (`ftm_airtime_pct`, 3 %), stretching
  the period if needed. A weak link or power saving caps the budget at 1 %,
  except while the dongle is being found: with power saving the search took
  55 s instead of 25 s (median, 250 cold starts), and the motor energy of that
  is far more than FTM uses.
* **Spread**: worked out from the session's own frames
  (`esp_wifi_ftm_get_report`), with a straight line taken off so the plane's
  movement does not count and reflections barely do. Until 25 Dec 2026 it was
  half the change in range between two sessions, movement included: in flight
  that read as poor sessions, two thirds of them went to 64 frames, and the
  dongle was found 3 s later with VIO and 20 s later without (mean).
* **No result**: a session is given up after twice its expected length, at
  least 5 s (it was 15 s), and stopped in the driver. The next starts 1 s
  later, so that a late result is not taken for its own.
* A new setting needs the same decision twice (no flapping), except an urgent
  step down. The real session length is learned and used in the next choice.

Estimated per session (a frame exchange taken as 0.3 ms of airtime, about
84 % of frames valid, 2 m spread per frame):

| Frames | 200 ms period | 300 ms | 500 ms | 1000 ms |
|---|---|---|---|---|
| 16 (4 bursts) | 0.8 s, 0.60 %, ±0.55 m | 1.2 s, 0.40 % | 2.0 s, 0.24 % | 4.0 s, 0.12 % |
| 24 (4 bursts) | 0.8 s, 0.90 %, ±0.45 m | 1.2 s, 0.60 % | 2.0 s, 0.36 % | 4.0 s, 0.18 % |
| 32 (8 bursts) | 1.6 s, 0.60 %, ±0.39 m | 2.4 s, 0.40 % | 4.0 s, 0.24 % | 8.0 s, 0.12 % |
| 64 (8 bursts) | 1.6 s, 1.20 %, ±0.30 m | 2.4 s, 0.80 % | 4.0 s, 0.48 % | 8.0 s, 0.24 % |

(session length, share of airtime, noise of the session's range from frame
averaging). The averaging noise is not the real limit: reflections and
calibration leave about 1–2 m that averaging does not remove, so the
navigation never trusts a session better than ±1.5 m. Each range is
time-stamped at the middle of its session and applied to the position the
plane had then (a 5 Hz, 12 s history), so a session's length shows up as
delay before the correction, not as error: about half a session plus the
report, 0.5–4 s.

Telemetry and FTM share one radio. At these budgets FTM takes under 1.5 %
of the airtime, and the bench test measures how much it delays telemetry.

## Ranges in the navigation

All radio measurements go to the navigation filter (`core/nav_filter.cpp`,
`NavFilter::addRange`) and are applied at their measurement time:

* **FTM**: slant range from the dongle's antenna (`anchor_up_m` above the
  take-off ground, default 1 m; its position is *not* a parameter: it is
  found every flight, below), corrected for height with the barometer (an
  unknown height widens the uncertainty, most near overhead).
* **RSSI** (when FTM has been quiet for 3 s, e.g. beyond FTM range): the
  median signal against `rssi_p0_dbm − 10·rssi_exp·log10(range)`, ±5 dB,
  more in a bank (the antennas turn away), plus the plane's movement during
  the median's window. Close to the receiver's sensitivity only the stronger
  packets arrive and the median reads too strong; there (within 8 dB of the
  sensitivity) it is used only as **"at least this far"**.
* **Link lost**: nothing heard also says "at least as far as the edge of
  the link".
* A range far from the estimate is rejected at first; after 4 FTM (or 8 RSSI)
  rejections in a row the filter widens its uncertainty to the size of the
  disagreement and takes it. FTM and RSSI count separately.

Every range is also logged (`NavFilter::rangeLog`, the RNG message) with
where the plane thought it was when it was measured and what the filter
did with it: **used**, **rejected** by the gate, or **not used** (signal
strength while FTM is working, a range too old to place). The navigation
map draws them as rings round the plane (below).

One ground antenna gives a **distance, not a direction**: ranges hold the
distance to the dongle but the bearing still comes from heading, airspeed
and wind (or VIO). Passing close to the dongle, the bearing error turns into
distance error for a few seconds until the next FTM sessions.

## Finding the dongle on every flight (cold start)

The navigation's origin is the take-off point: where the plane was armed.
Homing, the home radius and the link-loss wait all use that point, which is
known exactly whatever the dongle's bearing. The dongle is near the pilot,
not necessarily there, and its place is found again on each flight
(`core/dongle_locator.*`, inside `core/nav_filter.cpp`). Before this, the
navigation assumed the dongle stood at the take-off point; launching 40 m
away made every range pull the position the wrong way, flight after flight.

1. **Ground ring.** While the plane sits still before take-off (gyro and
   accelerometer quiet for a second), FTM runs long sessions (64 frames,
   500 ms apart, under 0.5 % airtime). Their median is the dongle's distance
   from the take-off point, r0 (never trusted better than ±2 m: at ground
   level the reflections are strongest). A session that started less than
   4.5 s after any movement is dropped, and any movement (the plane picked up
   and carried) clears what was gathered, so the ring always belongs to the
   spot the plane is armed on.
   If the ring (plus its 1-sigma) is under 6 m, the dongle is beside the
   take-off point: it is located at once, with that uncertainty (measured,
   not assumed), and ranges correct the position from the first second.
2. **Candidates.** When the take-off roll starts (or the plane is thrown),
   6–24 candidate dongle positions are spread round that ring, one every
   ~10 m of circumference. Without a ring (no FTM on the ground, or armed
   while held) the first range in the air seeds a ring round the plane.
3. **Each FTM range** updates every candidate (a small 4-state Kalman filter:
   dongle north/east, and a wind correction) against the plane's position
   when the session was measured, and weighs it by how well it fits.
   Candidates that do not fit fade and are dropped; neighbours merge. The
   wind correction matters without VIO: the dead-reckoned path then drifts
   with the wind the plane does not know yet (~200 m a minute in the unit
   test), and the dongle and that drift are found together. With VIO the
   correction is held near zero (VIO measures the path).
   Each range's error includes the plane's own position uncertainty along
   the line of sight, 1.5 % of its distance from the take-off point (VIO
   scale, heading reference), and up to 1 m more at low elevation, where the
   ground reflection arrives almost with the direct path and makes the range
   long, always the same way. With VIO the weights fade (they remember
   about the last 50 ranges), so a path that has slowly drifted cannot make
   a few ranges outvote the geometry seen recently.
4. **Mirror image.** On a straight leg the same ranges fit a dongle on either
   side of the leg, so both keep their weight; the ground station shows
   "MIRROR: TURN". A turn resolves it.
5. **Lock**: one cluster holds ≥ 97 % of the weight for 8 ranges in a row,
   its spread is under max(10 m, 10 % of the range), its ranges fit, and the
   plane has seen it over ≥ 25° of bearing (or it is already within 4 m).
   A confident but wide cluster (ranges all biased long by reflections) is
   not locked: the plane keeps flying on the take-off point. The dongle then becomes two states of the navigation filter
   and ranges start correcting the plane's position (and refining the
   dongle) as before. Without VIO the wind correction found with it is
   applied to the wind and the position.
6. **"At least this far"** (weak RSSI near the sensitivity, link lost) and
   plain RSSI before the lock only nudge the weights: at most 2 nats each and
   at most every 2 s. A link that drops out cannot collapse the candidates
   onto a wrong place, and these never lock them (FTM only).
7. **Check behind the lock.** After the lock, ranges that keep disagreeing (4
   rejected in a row, or accepted but fitting badly over 10 with VIO) mean
   the plane's own estimate has drifted or the lock is wrong. In the
   simulator it is the plane nearly every time, so **the lock is kept**: the
   plane is corrected (its position widened along the line of sight and the
   range taken) and a second search runs behind the lock (without VIO only
   when it happens twice within a minute).

   That search starts like a new one: candidates round the plane at the
   measured distance, the lock among them (favoured only without VIO),
   weighed against the ground ring. It works on the plane's path *without*
   the lock's corrections since the check began, because a wrong lock bends
   the corrected path. When it settles (the usual rule or the ring fit):
   * it puts the dongle, seen from the plane, within 15 m of where the lock
     does, and within 30 m on the ground: the lock stays
     (`EV_DONGLE_KEPT`);
   * otherwise the lock was wrong: its corrections to the plane are taken
     back and the dongle moves (`EV_DONGLE_MOVED`, m).

   A search that has not settled after 45 s (as a rule there was no turn)
   ends with the lock kept if the last 20 ranges all agreed with it and it
   is not pointing clearly elsewhere.

   The state stays "located" throughout; `LNK.reach_st` bit 2 says a check
   runs, `dl_rechecks` counts them (`EV_DONGLE_RECHECK`). FTM ranges at the
   acquire rate meanwhile.

While the bearing is unresolved nothing that keeps the plane safe depends on
it: homing and the home radius use the take-off point; LNKWAIT is unchanged;
the "range grows while homing" check compares the range with what is
possible (distance from home + ring + margin, twice in a row) rather than
expecting it to shrink, because the dongle need not be at home.

**FTM "acquire" mode.** From the start of the take-off roll (or a check)
until the dongle is located, FTM runs its fastest: 16-frame sessions
`ftm_acq_period_ms` (300 ms) apart, for at most `ftm_acquire_s` (120 s).
Starting on the take-off roll rather than at lift-off, and at 300 ms rather
than the cruise setting's 500 ms, gives the fit its first rings during the
climb: over 140 cold-start flights the median lock came 18.5 → 13.5 s after
lift-off, located 132 → 134, error at the moment of lock p90 31 → 23 m (200 ms
was slightly faster, 11.5 s, but no more accurate and uses more airtime). More sessions give more
*independent geometry* only as the plane moves; the averaging gain within a
session is small next to the ~1–2 m reflection floor, so the rate, not the
frame count, is what speeds up the lock.

Limits: RSSI alone cannot locate the dongle (±40 % ranges): a plane without
FTM (classic ESP32) keeps its take-off-point navigation and uses RSSI only as
loose bounds. Before the lock (typically the first turn, 10–40 s after
lift-off in the simulator) ranges do not correct the position. After a
re-check without VIO, the take-off point's offset is only as good as the
dead-reckoned path; the ring bounds its radial part.

Ground reflections cannot give the bearing: the ground bounce depends only
on the two heights and the horizontal distance, the same in every direction.
CSI cannot separate the bounce (it arrives ~2 ns after the direct path; a
20 MHz channel resolves ~50 ns, 40 MHz ~25 ns) and one antenna has no
direction. CSI could later flag line-of-sight vs heavy multipath per session.

## Homing, the geofence, and steering by the range

**Which way is home.** The plane always knows where it is relative to the
take-off point from its own record of the flight: VIO (camera + IMU) or, without
it, dead reckoning on the IMU heading, the airspeed model and the wind. Homing
points at that: the take-off point for landing, and, once the dongle is
located, the dongle itself when the link is what is wanted (link lost while
hand-flown, or the radio-range geofence), since flying towards it is what
brings the link back. Ranges keep that record honest once the dongle is
located; before that they find the dongle.

**Without a position** (lost, or doubted because the range grew while
homing) but with ranges still arriving, the plane steers by the **range
rate**: range shrinking faster than 1 m/s, hold the heading; otherwise keep
turning right until it shrinks. This is the "gradient homing" a single
distance-measuring station allows. With the link lost there are no ranges at
all, so then it circles at height (LNKWAIT).

**Geofence** (set in Developer → Settings → Geofence, or `set fence_r_m` /
`set fence_range_m`; 0 = off):

| | Limit | Needs |
|---|---|---|
| `fence_r_m` | distance from the take-off point | the navigation estimate (VIO or dead reckoning) |
| `fence_range_m` | radio range to the dongle | an FTM range, or the "at least this far" bound when the signal is weak: no position needed |

Outside either for 2 s while airborne, the plane takes over, also from a
pilot flying by hand, and flies back (climbing to `link_alt_m`, homing as
above). Back inside with a 20 % margin it starts the hand-off orbit. To fly by
hand again the pilot releases manual and takes it again. Not during the
approach, flare, roll-out or a failsafe. If the fence is smaller than the
mission's own pattern (an orbit ~170 m out), it triggers in auto too.

## Channel width: 20 or 40 MHz

40 MHz doubles the raw rate and in principle halves FTM's timing error.
Espressif's own FTM example, however, recommends keeping the access point at
20 MHz "as it gives more accurate results", and a 2024 ESP-IDF change added a
separate calibration for 20 MHz FTM with a 40 MHz access point. So 40 MHz has
to earn its place, and `radio::BandwidthController` decides on the plane:

| | Condition |
|---|---|
| Start | both ends at 20 MHz (the ESP32-S3 defaults to 40) |
| Up to 40 | `radio_bw` ≥ 1, tier GOOD, not long-range, signal ≥ −65 dBm, heartbeat loss ≤ 3 %, all for 10 s; not hand-flown; not backing off; (`radio_bw` 1) 3+ FTM sessions at 20 MHz to compare with, and FTM at 40 MHz no worse than at 20 |
| Down to 20 (at once) | signal < −72 dBm, loss > 8 %, tier not GOOD, long-range mode, not joined, or (`radio_bw` 1) FTM at 40 MHz worse: < 50 % valid frames, or spread > 1.3 × the 20 MHz spread (3+ sessions each) |
| Grace | for 7 s after a change settles, loss and a WEAK tier do not count (the change's own ~1 s blank shows as loss in two 2 s windows, and a better tier must hold 3 s); weak signal, a lost link, long-range mode and FTM still count at once |
| Back-off | 30 s after a fall-back, doubling (to 4 min) when it falls back within a minute of going up; FTM-worse holds 20 MHz for 4 min |
| Handshake | plane: `$BW,40,seq` → dongle sets its access point, answers `$BWACK,40,seq`. No answer in 2 s: back to 20 with a back-off |
| Safety | the dongle drops back to 20 MHz by itself after 1.5 s without hearing the plane; the plane repeats its width every 3 s; while hand-flown it never switches up (a re-negotiation blip must not cost pilot frames) |
| FTM | paused from the request until 1 s after the answer; a session that overlapped a change is thrown away |

FTM keeps separate statistics and calibration per width: `ftm_off20_m` /
`ftm_off40_m` (offset subtracted) and `ftm_sd20_m` / `ftm_sd40_m` (error
floor), both 1.5 m until the bench measures them. Throughput is not the
reason here: the plane's telemetry needs ~2–20 kbit/s; video uses the Pi's
own Wi-Fi.

Whether the access point can change width while the plane stays joined, and
how long the re-negotiation takes, is not documented clearly; the bench test
measures it (the simulator assumes a 150–900 ms blip).

### Airspeed without a pitot

There is no pitot for now, so the filter's airspeed comes from a model:

`dVa/dt = (T(throttle, Va) − D(Va, bank)) / m − g·climb / Va`

with thrust `T = air_thrust_n · r² · (1 − Va / (air_prop_speed_mps · r))`
(`r` = throttle / `thr_climb`; `static_thrust_n` and `prop_speed_mps` when
these are 0), drag from `cd0_air`, the wing span and the bank angle, and the
climb term from the barometer. The model never goes below 80 % of the stall
speed while flying. While VIO is tracking in steady flight, `cd0_air` is
learned (30 s time constant) and kept until the power goes off.

VIO's speeds are given three times their own error, and do not move the VIO
scale: only climbs (against the barometer) and ranges to the dongle do. Taken
at their word, 20 a second, gusts pushed the scale up to 50 % off and the
airspeed 1–3 m/s low (found Dec 25, [best-range-speed.md](best-range-speed.md)).

The simulator's thrust curve (JSBSim, 8×6 propeller) fits 9.2 N falling to 0
at 50 m/s between 12 and 22 m/s; the take-off values (6.2 N, 28 m/s) are far
too pessimistic in flight. On the real plane, fit `air_thrust_n` and
`air_prop_speed_mps` from a flight log with VIO (or a GPS borrowed for one
flight): steady level legs at three throttle settings.

## Link lost while flying by hand (LNKWAIT)

Before: no ground frames for 1 s while hand-flying → immediate emergency
landing. Now the flight controller enters **LNKWAIT**:

1. climb to at least `link_alt_m` (15 m) — height helps the line of sight;
2. fly towards the take-off point if the navigation knows where it is (VIO,
   dead reckoning, or a radio-only position less uncertain than half the
   distance with a range in the last 30 s), otherwise circle;
3. wait up to `link_wait_s` (30 s). Link back: the pilot can take control at
   once; at the end of the wait it holds the hand-off orbit (still homing for
   up to a minute) and lands. No link: the usual glide-down failsafe.

Safeguards: the wait is used once per hand-flown stretch (a link flickering
at the edge does not restart it); the flight-time limit still applies; if the
radio range grows for 15 s while homing, the position is doubtful, homing
stops until VIO is back, and it circles (`EV_HOME_DOUBT`). `link_wait_s 0`
restores the immediate landing.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `ftm_mode` | 1 | 0 off, 1 adaptive, 2 fixed (`ftm_frames`, `ftm_period_ms`) |
| `ftm_frames`, `ftm_period_ms` | 32, 200 | fixed-mode setting |
| `ftm_airtime_pct` | 3 | airtime budget on a good link |
| `anchor_up_m` | 1 | dongle antenna height above the take-off ground (its position is found every flight) |
| `ftm_acquire_s` | 120 | fastest FTM while the dongle's bearing is unresolved, at most this long; also the search's time limit (0 = no search) |
| `ftm_reach_m` | 150 | FTM reach (slant): autonomous flight turns back at 80 %; shortened in flight when sessions fail closer |
| `search_rmin_m`, `search_rmax_frac` | 30, 0.6 | the search's range band: turn away below, turn back above this fraction of the reach |
| `ftm_acq_period_ms` | 300 | FTM session spacing while searching (from the take-off roll until located) |
| `dl_fit` | 2 | FTM ring fit: 0 off, 1 shown, 2 also locks early when the geometry is good and starts a check of a lock it clearly disagrees with (VIO only) |
| `dl_fit_sd_m`, `dl_fit_frac`, `dl_fit_mirror` | 5, 0.05, 25 | the fit lock's limits: error (m, or fraction of the range), mirror Δχ² |
| `orbit_r_m` | 50 | orbit radius beside the located dongle (or the take-off point), on the circuit side |
| `search_alt_m` | 0 | lowest height for the search and the orbit's circles (0 = `target_alt_m`); set above the trees where there are some |
| `radio_bw` | 0 | 0 = 20 MHz only (default since Dec 19: 40 MHz parked, see deferred.md), 1 = 40 MHz on a strong link when FTM is no worse there, 2 = 40 MHz whenever the link allows |
| `ftm_off20_m`, `ftm_off40_m` | 0, 0 | FTM offset per width (bench; subtracted) |
| `ftm_sd20_m`, `ftm_sd40_m` | 1.5, 1.5 | FTM error floor per width (bench) |
| `rssi_p0_dbm`, `rssi_exp` | −40, 2.2 | signal at 1 m and path-loss exponent (calibrate on the bench) |
| `cd0_air`, `wing_span_m` | 0.04, 2.0 | airspeed model drag (starting value) |
| `air_thrust_n`, `air_prop_speed_mps` | 0, 0 | in-flight thrust line (0 = the take-off values) |
| `link_wait_s`, `link_alt_m`, `link_home_r_m` | 30, 15, 25 | link-loss wait, minimum height, "home" radius |

## Simulator

`sim/sil.py --radio` simulates the link: heartbeats at 10 Hz, the signal
falling with distance and bank, packet success sliding from 100 % to 0 over
the 10 dB around the sensitivity (−90 dBm, −96 dBm in LR mode), FTM sessions
with real burst timing, per-frame noise, 84 % valid frames and a slowly
wandering ~1 m offset, and FTM failing beyond `--ftm-range` (150 m).
`--pilot random` flies the manual windows with random banks, climbs, dives
and throttle. Manual frames get through only while the link holds.

New options: `--dongle N,E` (where the dongle really is; the flight
software is not told), `--multipath M` (ground reflections: up to M m extra
range at low elevation, varying with range), `--ftm-outliers P` (P % of
sessions 5–15 m long), `--ftm40-gain` (FTM noise at 40 MHz relative to 20;
above 1 = worse), `--bias40`, `--bw-blip MIN,MAX` (the width change's link
blip), and `--assume-dongle-home` (the old assumption, for comparison).

**Cold-start suite** (`sim/coldstart.py`): flights in a row, each a fresh
flight computer with the dongle 0–150 m from the take-off point in a random
direction, a random runway heading and wind, ~25 s still on the ground
before arming. Scenarios: clean, reflections + outliers, VIO dropping out,
no VIO, 40 MHz on a strong link, 40 MHz worse for FTM (must stay at 20), link
lost while hand-flown (LNKWAIT). Each is also flown with the old assumption.
`no_vio` is judged on the position relative to the dongle only: without
VIO the plane's own position drifts ~60 m from take-off in 30 s, so the
dongle's place in take-off coordinates mostly measures that drift (a lock
13–17 m off relative to the plane showed as 54 m "dongle error").

First results, 2 flights per scenario (seeds 1–2), 14 fresh flights. "Rel"
is the error of the plane's position *relative to the dongle* after the lock,
the quantity ranges correct; "home" is the worst error relative to the
take-off point, what homing uses. "Old" is the same flight assuming the
dongle at the take-off point.

| Scenario | Dongle from take-off | Located after lift-off | Dongle error | Rel (median / max) | Home max | Old home max |
|---|---|---|---|---|---|---|
| clean | 115 m / 137 m | 62 s / 45 s | 15 / 11 m | 7 / 16 m, 23 / 34 m | 49 / 25 m | 52 / 24 m |
| reflections + 5 % outliers | 133 m / 19 m | not / 56 s | — / 2 m | — , 6 / 12 m | 23 / 13 m | 23 / 17 m |
| VIO drops out at 45 s | 100 m / 42 m | 37 s / not | 7 / — m | 4 / 10 m, — | 15 / 21 m | 48 / 56 m |
| no VIO at all | 40 m / 59 m | not / not | — | — | 25 / 9 m | 63 / 195 m |
| 40 MHz, strong link | 40 m / 32 m | 14 s / 17 s | 10 / 2 m | 6 / 14 m, 3 / 7 m | 18 / 10 m | 26 / 10 m |
| 40 MHz worse for FTM | 10 m / 9 m | 26 s / 11 s | 2 / 9 m | 7 / 13 m, 6 / 21 m | 12 / 22 m | 20 / 22 m |
| hand-flown, then link lost | 41 m / 106 m | not / 55 s | — / 3 m | — , 4 / 22 m | 95 / 40 m | — |

* Located in 9 of 14 flights; **never onto a wrong place** (every lock
  within 15 m). Where it was not located the plane flew on the take-off
  point as before, and its homing error was never worse than with the old
  assumption (up to 195 m worse with it, no VIO).
* Not located: no VIO (the dead-reckoned path drifts ~20 m in the first
  seconds after take-off from airspeed-model error, which turns with the
  plane and so is not a constant wind), strong reflections from a dongle
  133 m away (all ranges long the same way: a confident but wrong cluster
  33 m off, kept unlocked by its spread), and short flights.
* 40 MHz: with a strong link it went up and came back down as the plane
  flew out; with FTM worse at 40 MHz it tried once, measured it worse and
  stayed at 20. Sessions overlapping a width change were thrown away (1–2
  a flight).
* The no-VIO fly-away regression (flown out ~450 m by hand, link lost)
  depends heavily on the flight: over five seeds it now lands 117–389 m from
  the take-off point, against 13–491 m before (dongle assumed at home). Two
  things were fixed on the way: without VIO the re-check now only widens the
  position on rejections (widening wind and heading on loose fits hurt dead
  reckoning), and "range grows while homing" allows for RSSI ranges ~40 %
  off far out.
* Found and fixed on the way: a flight hand-flown at random locked onto the
  mirror image across the runway line after its own path had drifted ~20 m;
  now the weights fade with VIO, far-out ranges count less, and a lock needs
  8 ranges in a row.

Regression scenarios (`sim/regression.py`, all without a pitot):

| Scenario | What it checks |
|---|---|
| `radio_flyaway_link_lost` | flown out by hand until the link drops: LNKWAIT, home, land within 150 m of the take-off point |
| `radio_random_pilot` | a minute of random hand-flying, often far out of FTM range |
| `radio_random_pilot_vio` | the same with VIO |
| `radio_rc_lost_random_pilot` | the ground station dies mid-flight (laptop, not radio): LNKWAIT |
| `radio_circuit_no_pitot` | an auto circuit on the airspeed model |

and the random Monte-Carlo set adds hand-flown radio segments with faults to
about a third of its runs. The navigation check is the error in **distance
from home** beyond 25 % of that distance (what one antenna can fix).

What the simulator showed (and changed in the code):

* With the true signal model, the plane flown out to 450–1000 m came back,
  its distance-from-home error stayed within about 25 % of the distance, and
  it landed 95 m from the take-off point after a link loss at 450 m.
* RSSI near the receiver's sensitivity is biased strong (only the lucky
  packets arrive): used two-sided it made the plane believe it was close and
  fly away. Hence the one-sided use and the link-lost bound.
* The RSSI median describes the plane ~0.75 s ago: now time-stamped so.
* Passing near overhead, the bearing error becomes a distance error of up to
  ~70 m for a few seconds.
* A random pilot can take the plane 1 km out; with RSSI only it then lands
  where it is (position doubtful) rather than home. The ground station must
  not rely on the plane coming back from beyond the link.

Unit tests (`tests/test_main.cpp`): airspeed model (learned `cd0_air` 0.040
for a true 0.045; airspeed error 0.4 m/s vs 3.3 m/s without the model after
40 s without VIO), 5 minutes without VIO (dead reckoning 1086 m; with FTM
finding the dongle 35 m, with the dongle given 22 m; RSSI with the dongle
given 101 m), link tiers, slim profile, FTM choices. Cold start: the dongle
100 m away in four directions with a ground ring (located, 1–3 m), a
straight leg (stays unresolved: mirror), the same with turns (located),
link-loss bounds before the lock (no collapse), 10 % of sessions 10 m long
(located, 2 m), a wrong lock 100 m off (re-checked and found, 5 m), the
plane carried after the ring was measured (ring re-measured where it now
sits). Channel width: up after 10 s strong, down at once when weak,
back-off, no answer, hand-flown, FTM worse at 40 MHz, long-range mode.

## Bench test (do this first)

`firmware/FtmBench` (on the plane's board) with `firmware/Dongle` (on the
dongle), at taped distances from 2 to 50 m, outdoors:

1. `d 10` then `run`: it cycles 0 (telemetry only), 8, 16, 24, 32, 64 frames
   × 100–2000 ms periods, 20 sessions each, while sending telemetry-sized
   packets, and prints a CSV line per session and a ping summary every 10 s.
2. From the output: the real session lengths (does the model hold?), valid
   frames, the spread at a fixed distance, the offset (FTM − tape) to
   subtract, whether 8 frames and periods under 200 ms / over 1 s are
   accepted by this ESP-IDF, and how much FTM delays telemetry. `frame_sd_m`
   is the spread within a session (over 3 m, or under 60 % valid frames, the
   plane asks for 64 frames); `free_heap` must not fall from session to session.
3. Walk away with the dongle on the laptop: the signal at each distance
   gives `rssi_p0_dbm` and `rssi_exp`, and the distance where pings start to
   fail gives the sensitivity (the code assumes −90 dBm; −96 dBm in LR).
4. Channel width: `bw 40` / `bw 20` switch both boards (the dongle by the
   same `$BW` line the plane uses), then `run` again: valid frames, spread
   and offset at each width and distance (for `ftm_off20_m`, `ftm_off40_m`,
   `ftm_sd20_m`, `ftm_sd40_m`), airtime per session, and `bwtime`: how long
   the link stops when the width changes and whether the plane stays joined.
5. Then on the plane with `GS_DONGLE 1`: `wifi` on the USB console shows the
   tier, signal, LR state, channel width and the FTM choice.

## FTM reach in practice

Before the search below, the orbit drifted downwind and the plane spent
25–60 % of a cold-start flight beyond FTM's assumed 150 m, so the dongle was
often located only when it came back closer. The real reach comes from the
bench test; antenna placement matters most (see hardware.md).

## Searching for the dongle and staying within FTM reach

**The reach** (`core/ftm_reach.h`) starts at `ftm_reach_m` (150 m until the
bench says otherwise) and is learned again on every flight. Three FTM
sessions in a row that fail in the air while the link itself is fine (the
dongle heard in the last 0.5 s, not long-range mode, no width change) make
it the last good range × 1.1, never under 40 m (event "FTM ranging reaches
less far than set"). Each success beyond 90 % of the reach raises it by
10 %, up to `ftm_reach_m`. No success for 5 s, with failures since, means
the plane is out of reach now.

**The range judged against it**: the distance to the located dongle, or
before the lock the last FTM range (at most 5 s old); out of reach counts as
beyond it.

**Turning back** (the search and the orbit; not hand-flying, and not the
circuit or the tuning racetrack, which stay on the runway line): past 80 % of the reach the plane flies back, and
resumes its pattern under 60 % (event "near the edge of FTM ranging"). Back
toward:

1. the located dongle (the centre of the orbit's circle round it);
2. before the lock, the locator's leading guess once it holds half the
   weight, but only while FTM ranges arrive: out of reach nothing would
   correct a wrong guess (a mirror image), and one flight chased one 420 m
   out;
3. otherwise, with a position (VIO or dead reckoning), the take-off point,
   where FTM reached the dongle on the ground, circling by it (`orbit_r_m`)
   until ranges come in (the pattern resumes then, even above 60 %). The
   circle is on the circuit side unless the ground ring is at least half the
   reach (then centred: a far-side dongle 147 m out was beyond reach of an
   offset circle and never located);
4. with no position at all, the range rate.

The circuit's downwind leg is always flown in full, even beyond reach: the
approach is flown from where the final turn ends, and ending the leg early
put the touchdown 220–270 m down the runway line. The tuning racetrack is
not limited either: moved back into reach, the landing circuit after it
started elsewhere and clipped a tree. The orbit is not left for the circuit
while turning back.

**The search** (phase SEARCH): after the climb of an orbit mission, when
FTM has worked this flight and the dongle is not located yet, the plane
searches first, for at most `ftm_acquire_s` (120 s), at `target_alt_m` or
`search_alt_m` if that is higher (set it above the trees on a field that has
them; at 25 m by default it climbed through the time before VIO dropped out
and 3 of 20 such flights never located the dongle); the orbit follows on the lock or when the time is up (event
"search over"). Not before a circuit or the tuning racetrack: both start
from the climb-out on the runway line, and after a search the approach would
not line up with the runway (and the racetrack ran into trees). It flies:

* with VIO and a ground ring: a circle beside the take-off point on the
  circuit side, the largest (at least 40 m radius) with 2R + ring ≤ 70 % of
  the reach, so a dongle anywhere on the ring stays within it;
* otherwise (no VIO, no ring, or a ring too large for such a circle): a
  range band, `search_rmin_m` (30 m) to `search_rmax_frac` × reach (0.6):
  circle while inside, close in by the range rate above it, fly straight
  out below it.

**The orbit** (the mission's, and the hand-off orbit once home): a circle
of `orbit_r_m` (50 m) beside the located dongle; before the lock, beside the
take-off point if the ring is under 60 % of the reach (with VIO), else the
range band. The mission's orbit flies at least `search_alt_m` up too. Without a
dongle this flight, the plain 20° orbit as before.

**On the circuit side**: every circle's centre is one radius to the right of
the take-off heading (the circuit turns right, and that side is the one kept
clear), so the circle touches the point it is about and lies wholly on that
side; the plane passes over the dongle once a lap and stays within 2 × 50 m
of it. In the browser simulator's field all the trees are on the other
side; centred circles, and turn-backs across it, glided into them.
Circles are flown as a bank command: the bank the circle needs at the ground
speed now (v²/gR) plus a ground-track correction, at most 30° (at 20° a 50 m
circle cannot be held downwind in 4 m/s of wind; the plain drifting orbit
went out to 170 m every lap).

**Hand-off orbit** (after a pilot lets go, or after the geofence brought the
plane back): its homing minute ends for good once it has reached home
(within `link_home_r_m` + 10 m); then it circles like the mission's orbit.
Flying "home" again after passing over it was a U-turn out of a 120 m
radio-range fence and back, six times in two minutes.

**Hand-flying** is not limited: the ground station warns at 80 % of the
reach ("Near the edge of FTM ranging") and beyond it ("OUT OF FTM RANGING
REACH").

Results (160 cold starts: the 140 below plus 20 with a 90 m real reach):

| | Before | Now |
|---|---|---|
| dongle located | 111 / 140 | 130 / 140 (149 / 160) |
| flights passing all their checks | 110 / 140 | 115 / 140 |
| median time to lock, flights both versions locate | 25.5 s | 27 s (no VIO: 34.5 → 42.5 s; multipath 25 → 22.5 s) |
| search and orbit beyond the real reach | — | mean 10 %, median 3.5 %; most of it is the search's first seconds after a climb away from a far dongle |
| landing circuit beyond the real reach | — | about 45 % of its time (the full downwind leg) |
| real reach 90 m, set 150 m | — | 19 / 20 located, ~48 % beyond reach while it learns |

## Where the FTM rings cross: the ring fit

On the map, consecutive FTM rings round the plane usually cross at the
dongle. The locator already uses that (every range weighs every candidate),
but it locks late on purpose: in clean flights its leading guess was within
15 m of the dongle 2–9 s after lift-off while the lock came at 25–38 s, and
a looser rule (90 % for 3 s) would have locked about a quarter of flights
20–40 m off. What it lacked was a way to tell good geometry from bad.

**The fit** (`core/ring_fit.h`): a least-squares solve for the dongle's
position and one common range offset (the slowly wandering bias) over the
last 30 s of FTM rings (at most 40, at least 6), each centred where the
navigation says the plane was at the middle of its session. Weights from the
range error, the plane's position uncertainty and the path's shape error;
Huber weights beyond 3 σ for outliers and reflections. It starts from the
locator's leading cluster and from its mirror across the plane's path:

* if both starts end in the same place the geometry is unambiguous
  ("mirror" 999); otherwise the extra chi-square of the worse one says how
  clearly the mirror image is ruled out;
* the error ellipse comes from the rings' geometry, inflated when the
  residuals are larger than the stated range errors;
* how wide the path has been across itself is reported (an in-line path
  cannot fix the side).

What one pair of rings can do: in search mode a ring comes about every
0.8 s, ~10 m apart at 12 m/s. At 100 m the crossing moves along the path by
about range ÷ baseline × √2 × the per-session noise (~0.5 m in the
simulator), ~8 m: a bearing to ±5° at best when the dongle is to the side,
nothing when it is ahead or behind (the rings are nearly tangent), and two
mirror answers on any straight leg. The fit uses tens of metres of path.

**The lock** (`dl_fit 2`, with VIO only): the fit's error under
max(`dl_fit_sd_m` 5 m, `dl_fit_frac` 5 % of the range), the mirror ruled out
by `dl_fit_mirror` (Δχ² 25), residuals consistent (χ²/dof ≤ 3), and the
locator's leading cluster holding ≥ 60 % within the fit's 3 σ + 5 m; the
lock is then the leading cluster's, as with the usual rule, which still
locks on its own as before. `dl_fit 1` shows the fit only, `0` turns it off.

**The re-check after the lock** (with VIO): the fit goes on with fresh rings,
starting from the located dongle. When a fit passes the same tests (error,
mirror, χ²) but lies more than its 3 σ + 10 m from the located dongle for
10 s in a row, a check behind the lock starts (`dl_fit 2`
only; with `dl_fit 1` it is just shown). Event `EV_DONGLE_FIT_DOUBT` with the
distance apart. Not for a lock measured beside the take-off point (that one
is never checked), nor without VIO, where the path itself is what drifts.
Note: the rings' centres come from the navigation, which the locked dongle
has already corrected, so a wrong lock pulls the fit part of the way with
it; the re-check catches gross errors, not small ones.

**CPU.** One solve with 40 rings is ~130 k instructions (~1 ms on the
ESP32-S3). It is split over two control cycles: the fit from the guess in
the cycle the ring arrives, the fit from the mirror and the verdict in the
next, so no cycle carries more than about half of it.

**Faster rings on a weak link.** Beyond ~100 m the link turns WEAK, and FTM
was cut to 1 % airtime: 32 frames every 500 ms, one ring every 3–4 s. While
the dongle is not located (≤ `ftm_acquire_s`) the search now keeps its short
sessions (16 frames, 200 ms) within the usual budget; SLIM and lost still
pause.

**On the map**: the fit's point and its 1-σ ellipse, labelled with the
error, rings used and "mirror?" while the mirror is not ruled out (Settings → "Show where the FTM
rings cross"). After the lock, the re-check's point and ellipse, faint while
it agrees; red, with a dashed line to the located dongle and the distance,
while it disagrees. Telemetry: the `DFT` message.

Results (thresholds chosen on cold-start seeds 1–10, judged on 11–20;
"before" is the same flights with step 4's code):

| | Before | Now (seeds 11–20) | Now (all 140) |
|---|---|---|---|
| median time to lock, flights both locate | 24.5 s | 15.5 s | 30 → 19 s |
| located | 64 / 70 | 66 / 70 | 130 → 132 / 140 |
| position-to-dongle error at the moment of lock, median / 90 % | 11.8 / 36 m | 7.4 / 32 m | 11.6 / 39 → 8.2 / 31 m |
| position-to-dongle error after the lock, median / 90 % | 5.3 / 11.5 m | 5.4 / 10.8 m | 5.3 / 11.5 → 5.8 / 11.9 m |
| final dongle error, median / 90 % | 8.6 / 24.8 m | 7.5 / 27.0 m | 8.8 / 25.7 → 8.0 / 27.7 m |

Stricter limits (4 m, 3 m, Δχ² 50) were no more accurate and slower.

## Without a pitot: lift-off speed and bank angle (Dec 19)

Two faults, found when the browser simulator flew without a pitot (22 of 120
flights ended in a spiral onto a wingtip, seconds after lift-off; 0 of 120
with both fixes):

* At lift-off the filter's airspeed restarted at 5 m/s instead of the roll
  speed (~12.5 m/s): the flight controller zeroes `rollSpeed` in the same
  step. The difference was taken for wind, up to 13 m/s of it.
* The attitude estimator's turn compensation assumed `cruise_speed_mps`
  (12 m/s) while the plane flew 19 m/s. It under-read the bank by up to 15°,
  so the plane banked to 45° and lost height. It now uses the navigation's
  airspeed (0.7-2 x cruise speed) with VIO and while dead reckoning, else
  cruise speed. Using it with VIO only made camera dropouts worse: the
  assumed speed jumped at each dropout.

Cold starts, 40 flights each, before → after (median / 90 %):

| | Dongle error | Plane-to-dongle error |
|---|---|---|
| clean | 7.5 / 21.8 → 3.2 / 9.7 m | 6.3 / 12.9 → 2.4 / 4.5 m |
| VIO dropouts | 7.6 / 19.9 → 4.4 / 29.8 m | 4.6 / 8.3 → 2.6 / 5.4 m |
| no VIO | 26.7 / 74.4 → 10.6 / 43.5 m | 5.2 / 7.7 → 3.5 / 5.2 m |

Time to lock is about the same in the median but longer in the slowest tenth
with VIO dropouts (44 → 68 s).

## The bearing to the dongle on the map

FTM measures distance, not direction. The ground station works the bearing
out and draws it for the whole flight (`NavProject.bearing`): while the
dongle is being found, towards where the rings cross (or the leading
candidate when it holds over 30 %), dashed, with "mirror?" while the other
side is not ruled out; once located, from the plane's and the dongle's
positions. Worse than ±60° reads "no direction yet". Over 40 simulated
flights it was there 99 % of the airborne time (83 % located, 16 % finding);
located: median error 1.6°, 90 % 5.6°, inside its stated ± 91 % of the time;
finding: median 3.1° but 90 % 35°, because it can be on the mirror side.

## Other Wi-Fi networks: tested, not used

Idea: stationary networks nearby as extra landmarks, their positions learned
in flight from how their signal changes as the plane moves (nothing known
beforehand). Tested Dec 19 with the real navigation filter: a grid over each
network's position and strength, its readings fed to the filter as signal
strength with both uncertainties; "perfect" = positions and strengths given,
the most it could bring. 80 flights of up to 140 s, 6 networks 80–400 m out (2.7 heard
on average); VIO and the dongle lost at 45 s where stated. Position error,
median / 90 %:

| | Dongle only | + learned networks | + perfect knowledge |
|---|---|---|---|
| VIO working | 4.6 / 9.2 m | 4.6 / 9.2 m | 4.5 / 9.1 m |
| VIO lost | 6.7 / 17.4 m | 6.7 / 17.2 m | 6.8 / 17.6 m |
| VIO and dongle lost | 23.7 / 61.4 m | 22.3 / 58.2 m | 19.9 / 51.1 m |

With 12 networks from 40 m out: no change with VIO or the dongle, 21.4 /
49.8 m with both lost. The learned positions were wrong by about 70 % of the
network's distance: the plane stays within ~100 m, so a far network's signal
hardly changes, and shadowing (±4 dB) hides the rest.

Listening costs the link (60 flights each): one channel (110 ms) every 5 s:
heartbeats lost 4.2 → 5.4 %, otherwise no change; one channel every second,
started without regard to FTM: no FTM range got through and the dongle was
never found; a full scan every 5 s: no link for 21 % of the flight. Networks
on the dongle's own channel can be heard for free, but with two of them
nothing changed either. So only the dongle is used. Worth another look only
for flights that must go on without both VIO and the dongle.

## Starting the search early when the climb leaves FTM's reach

The climb to `target_alt_m` flies straight. With the dongle already 120–150 m
from the take-off point (150 m reach) that carried the plane well past reach
before the search began. Now, from 5 m up, a climb that is past 80 % of reach
(the same test as the turn-back) hands over to the search at once: the search
keeps climbing to its height and its turn-back flies back into reach. Below
5 m the climb stays straight. Only when a search is wanted (orbit mission,
dongle not located). Over 140 cold starts, flights with the dongle 120 m+ out
spent 17 % of the search/orbit beyond reach instead of 26 % (median 23 →
16 %); located, lock time and dongle error unchanged (5 m and 6 m measured
the same; 5 m chosen).

## A mirrored lock without VIO: the ring fit as a second opinion

Without VIO the candidates carry their own wind, and a wrong wind with the
dongle mirrored across the path fits the same ranges: one cold start locked
137 m off with a 4 m error estimate and flew 1 km away. The ring fit (on the
dead-reckoned path, no wind) had the dongle on the right side. So a no-VIO
lock now waits while the fit is clear (error ≤ 10 m) and puts the dongle more
than its 3 σ + 30 m from the leading cluster, both relative to the plane (the
cluster's after its wind correction). No-VIO over 20 cold starts: farthest
from home 1046 → 228 m, worst position-to-dongle error 436 → 48 m, 20/20
located, median lock 40 → 45 s. VIO flights are unchanged.

## A fly-away without VIO, found and fixed

With no VIO and the link nearly gone, the only radio information was a fixed
"at least 246 m away" bound from the link loss. The estimate sat at ~200 m
with its bearing wrong; homing from it flew the plane away (500 → 1440 m).
Each bound pushed the estimate out and the filter explained that as wind
(2 → 15 m/s), so the estimated ground speed was zero and the estimate stayed
put, and the "range grows while homing" check never fired (the bound never
changed). Fixed by:

* "at least" bounds correct the position (and the dongle) only, never the
  wind or airspeed;
* without VIO the wind estimate is capped at 10 m/s;
* without VIO, homing is doubted (stopped: range rate if ranges arrive, else
  circling where it is) when the wind estimate moves more than 3 m/s since
  homing began, or when a lower bound stays more than 20 % beyond the range
  the estimate expects for 15 s.

That flight now lands 548 m out. The regression's flyaway test (no VIO,
flown ~450 m out by hand) is now handed over at the end of the climb and
judged on six seeds: where the plane was when the pilot took over changed
the result more than the recovery did (the old code with the orbit at 18°
instead of 20° landed 89–542 m).

## Keeping the filter's covariance valid

VIO measures ground speed, which is airspeed plus wind: from lift-off the
airspeed and wind states are linked almost perfectly, and their part of
the covariance is nearly singular. In 32-bit floats that rounded into an
invalid covariance (a negative uncertainty), and then an impossible update
could pass the consistency gate, which only looks for large positive
values. In one cold-start flight that sent the position estimate to tens of
kilometres seven seconds after lift-off. Three changes in
`NavFilter::update` / `conditionP`:

* an update whose innovation covariance is not positive definite (or whose
  normalised innovation is negative) is refused;
* the covariance update uses the Joseph form, `(I − KH) P (I − KH)ᵀ + KRKᵀ`;
* after conditioning, a Cholesky check; if P is still not positive
  definite, a little is added to its diagonal until it is.

Cold-start suite, 20 flights per scenario (140 flights):

| | passed | located | located > 20 m off | dongle error median / p90 | worst |
|---|---|---|---|---|---|
| before | 100 | 84 | 14 | 5.8 / 26.5 m | 296 m (and one estimate at ±175 km) |
| refuse + Joseph | 100 | 89 | 18 | 10.1 / 29.4 m | 87 m (13–22 good VIO updates refused per flight) |
| refuse + Joseph + repair | **104** | 84 | **10** | 8.2 / **23.5 m** | 92 m |

The cold-start suite now fails any flight whose position estimate ends up
more than 1 km off.

## Overconfidence far from home (experiment `nav_exp`)

Without a pitot the airspeed comes from the thrust–drag model, which knows
nothing of steep banks, pull-ups and throttle slams. Flown hard (the random
pilot), airspeed, wind, VIO scale and heading offset trade off against each
other confidently and wrongly: in one flight the scale went 0.74–1.08 while
claiming ±1–3 %, and the heading offset jumped 7° while claiming ±0.5°. Far
from home the estimate was 100+ m off while claiming ±15 m. For about half
of the airborne time the error is more than 3× the claimed uncertainty.

`nav_exp` (experiment, default 0) adds: 1 = widen the airspeed model's
noise in steep banks, pull-ups and big throttle changes; 2 = floors on the
VIO scale (3 %) and heading offset (2°); 4 = once located, ranges also
correct the VIO scale. Random pilot, 12 flights each:

| nav_exp | home error median / worst | time error > 3× claimed | nav error median / max |
|---|---|---|---|
| 0 | 28 / 117 m | 52 % | 31 / 271 m |
| 1 | 34 / 109 m | 44 % | 25 / 187 m |
| 2 | 21 / 269 m | 30 % | 46 / 335 m |
| 4 | 29 / 99 m | 64 % | 38 / 190 m |
| 1+2 | 28 / 169 m | 44 % | 47 / 239 m |
| 1+4 | 36 / 109 m | 49 % | 26 / 185 m |
| 2+4 | 54 / 233 m | 38 % | 54 / 351 m |
| all | 24 / 187 m | 45 % | 57 / 332 m |

Cold starts (140 flights): 0 = 104 passed, dongle error median 8.2 m; 1 =
101, 6.5 m; 1+4 = 99, 7.3 m. None removes the overconfidence. 1 helps most,
but on CI's own seeds it fails two checks by a little, so it stays an
experiment for real flights.

## Range rings round the plane (map)

Each range puts the dongle on a circle round where the plane was when it
was measured (a sphere really; with the barometric height it is a circle at
the dongle's height). **Developer → Navigation & radio** draws the latest
ones (Settings → "Range rings on the navigation map", default 10), from the
first range on the ground onwards, before and after the lock: FTM as a thin
line, signal strength as a shaded band (its likely spread), "at least this
far" (weak signal near the receiver's edge, or the link lost) as a dashed
line, with a dot
where each was measured. They show exactly what the navigation had, with no
filtering; Settings → "Show rejected ranges" adds the rejected and unused
ones in red, dashed. Not drawn on the pilot's small map. The ring round the
located dongle stays as before. Rings from the ground are kept through
arming (they are centred on the take-off point); disarming clears them.

The locator already uses every one of these circles; drawing them shows
why a lock is slow (rings taken from nearly the same place barely cross).
In the browser simulator rings arrive 0.3 s after start and 95 % of ranges
reach the ground station at two per message
(`tests/test_browser_sim.js`).

### Signal strength in the search: A/B test

`rssi_bank` (experiment, default 0) changes how much signal strength counts
before the lock: 0 = a capped nudge of the candidates' weights at most every
2 s (as before), 1 = every range, still capped, 2 = every range, full weight.
Cold-start suite, 20 flights per scenario (140 flights each):

| rssi_bank | located | lock time median / p90 | dongle error median | located > 20 m off |
|---|---|---|---|---|
| 0 | 84 / 140 | 28 / 64 s | 5.8 m | 14 |
| 1 | 88 / 140 | 28 / 68 s | 6.2 m | 16 |
| 2 | 88 / 140 | 28 / 68 s | 6.2 m | 16 |

Modes 1 and 2 came out identical (the cap never bit). A bigger role for
signal strength locates a few more flights, no sooner, with slightly more
locks far off: no clear gain, so it stays at 0.

## Position lag on the map

`tools/measure_lag.js` flies the browser simulator and separates the
estimate's own lag from the telemetry's (8 circuits at 12 m/s):

| | median error | behind the plane | effective lag |
|---|---|---|---|
| estimate, same moment | 3.4 m | 1.5 m | 0.11 s |
| map, NAV every 0.2 s (USB, simulator) + 40 ms | 4.4 m | 3.3 m | 0.26 s |
| map, NAV every 0.5 s (radio) | 6.0 m | 5.1 m | 0.42 s |
| map, NAV every 2 s (save / slim) | 14 m | 14 m | 1.2 s |
| map, NAV projected forward by its age | 3.4–3.7 m | 1.4–1.5 m | 0.12–0.13 s |

Most of what the map shows behind the plane is the telemetry's age, not the
estimate; faster FTM would not change it.

Now (navproject.js): the ground station moves the last report forward by
its age along the plane's turn (turn rate from the bank angle,
g·tan(bank)/speed), at most 1 s old (older: shown where it was, hollow,
with its age). The age leaves out the smallest link delay seen (the ground
station cannot read the plane's clock), so the projection errs behind. And
NAV itself is adaptive on the dongle link (telemetry-protocol.md: 10 Hz on
a good link). Browser simulator, circuits with FTM running: 9.6 Hz on a
good link, airtime budget never exceeded, 2 Hz again 0.1–0.3 s after the
link turns weak; the projection is never more than 1 m ahead of the
estimate (95th percentile −0.2 m) and in turns no further to the side than
without it (+0.1 m). Against the true plane the median goes from about
2.7 m behind to about 1 m behind; the 95th percentile ahead is 1.1–2.2 m
(0.35–1.45 m unprojected), which is the estimate's own error (the track
rotation in deferred.md), not the projection's.

The estimate's own ~0.1 s turned out not to be a lag: the estimated track
is rotated 0.7–2.5° about the take-off point (a heading-reference bias).
Fitting a rotation leaves a time offset of about zero, and it did not
change with VIO's 60 ms delay or scale error removed in the simulator.

## Not done yet / open points

* Hardware: everything radio-side is compiled, not run.
* LR switching drops the association and re-joins; how long that takes on
  the bench decides whether ESP-NOW carries the slim set during it as
  intended.
* Per-frame FTM spread: check on the bench that the frames' own distances
  look right (`frame_sd_m`) and that `free_heap` stays level over a run.
* Found by the new hand-flown radio runs and fixed: after a glide-down
  landing in a field, the roll-out steered round towards the *runway's*
  heading at speed (a 36° swerve in under a second: a ground loop that
  dropped a wingtip). When it touches down more than 20° off the runway's
  heading, the steering now counts at most 15° of heading error (gentle
  rudder), and the spoilers wait while the plane is bounced or a wing is
  going down. (Holding the touchdown heading instead, or a slow turn of the
  target, made the browser simulator's glide landings nose over or tipped a
  wing in JSBSim: not kept.)
