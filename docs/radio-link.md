# Radio link to the ground dongle, radio ranging and link loss

This page covers the long-range link to the ground station through an ESP32
"dongle", how the plane measures its distance to it (FTM and signal
strength), how those ranges and a thrust–drag airspeed model keep the
navigation going without a pitot tube, and what the plane does when the link
is lost while someone is flying it by hand.

Status: the decision logic (link tiers, FTM choice, navigation updates, the
link-loss phase) is written, unit-tested and flown in the simulator. The
radio code on the ESP32s (`firmware/Dongle`, `src/dongle_link.cpp`) compiles
in CI but has **not run on hardware yet**: the bench test below comes first,
and several numbers here are assumptions it has to confirm.

## Hardware

| Part | Where | Notes |
|---|---|---|
| Plane ESP32-S3 (Nano ESP32 / XIAO ESP32S3) | plane | Already the flight controller. FTM needs an S2, S3, C3 or C6; the classic ESP32 builds the RSSI-only variant. |
| Ground dongle: a second ESP32-S3 (e.g. XIAO ESP32S3 with an external antenna) | laptop USB | Powered by the laptop, not the plane. Runs `firmware/Dongle`. |

The laptop only reads a serial port: no driver, no extra process, so object
detection and the rest of the ground software are not slowed. The dongle
uses none of the laptop's Wi-Fi.

## How the link works

* The dongle is a Wi-Fi access point **AircraftControl-GS** on a fixed
  channel (6), with long-range (LR) mode allowed and the FTM responder on.
* The plane (`TELEM_UART 2`, `GS_DONGLE 1`) joins it as a station on that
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
  the period if needed. A weak link or power saving caps the budget at 1 %.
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

* **FTM**: slant range from the dongle's antenna (`anchor_n_m`, `anchor_e_m`,
  `anchor_up_m`, default at the take-off point, 1 m up), corrected for
  height with the barometer (an unknown height widens the uncertainty, most
  near overhead).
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

One ground antenna gives a **distance, not a direction**: ranges hold the
distance from home but the bearing still comes from heading, airspeed and
wind (or VIO). Passing close to home, the bearing error turns into distance
error for a few seconds until the next FTM sessions.

### Airspeed without a pitot

There is no pitot for now, so the filter's airspeed comes from a model:

`dVa/dt = (T(throttle, Va) − D(Va, bank)) / m − g·climb / Va`

with thrust `T = air_thrust_n · r² · (1 − Va / (air_prop_speed_mps · r))`
(`r` = throttle / `thr_climb`; `static_thrust_n` and `prop_speed_mps` when
these are 0), drag from `cd0_air`, the wing span and the bank angle, and the
climb term from the barometer. The model never goes below 80 % of the stall
speed while flying. While VIO is tracking in steady flight, `cd0_air` is
learned (15 s time constant) and kept for the rest of the flight.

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
| `anchor_n_m`, `anchor_e_m`, `anchor_up_m` | 0, 0, 1 | dongle antenna position relative to the arming point |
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
40 s without VIO), 5 minutes without VIO (dead reckoning 1086 m, with FTM
21 m, with RSSI 100 m), link tiers, slim profile, FTM choices.

## Bench test (do this first)

`firmware/FtmBench` (on the plane's board) with `firmware/Dongle` (on the
dongle), at taped distances from 2 to 50 m, outdoors:

1. `d 10` then `run`: it cycles 0 (telemetry only), 8, 16, 24, 32, 64 frames
   × 100–2000 ms periods, 20 sessions each, while sending telemetry-sized
   packets, and prints a CSV line per session and a ping summary every 10 s.
2. From the output: the real session lengths (does the model hold?), valid
   frames, the spread at a fixed distance, the offset (FTM − tape) to
   subtract, whether 8 frames and periods under 200 ms / over 1 s are
   accepted by this ESP-IDF, and how much FTM delays telemetry.
3. Walk away with the dongle on the laptop: the signal at each distance
   gives `rssi_p0_dbm` and `rssi_exp`, and the distance where pings start to
   fail gives the sensitivity (the code assumes −90 dBm; −96 dBm in LR).
4. Then on the plane with `GS_DONGLE 1`: `wifi` on the USB console shows the
   tier, signal, LR state and the FTM choice.

## Not done yet / open points

* Hardware: everything radio-side is compiled, not run.
* LR switching drops the association and re-joins; how long that takes on
  the bench decides whether ESP-NOW carries the slim set during it as
  intended.
* Per-frame FTM spread: newer ESP-IDF versions give it through a separate
  call; the plane uses the change between sessions as a stand-in.
* Found by the new hand-flown radio runs and fixed: after a glide-down
  landing in a field, the roll-out steered round towards the *runway's*
  heading at speed (a 36° swerve in under a second: a ground loop that
  dropped a wingtip). When it touches down more than 20° off the runway's
  heading, the steering now counts at most 15° of heading error (gentle
  rudder), and the spoilers wait while the plane is bounced or a wing is
  going down. (Holding the touchdown heading instead, or a slow turn of the
  target, made the browser simulator's glide landings nose over or tipped a
  wing in JSBSim: not kept.)
