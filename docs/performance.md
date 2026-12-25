# Performance, timing and power

How the flight controller (ESP32-S3) and the vision computer (Pi Zero 2 W)
keep the control loop on time and the battery drain low, how to measure it,
and what was measured. **All measurements here are from PCs and CI machines:
nothing has run on the ESP32 or a Pi yet**, so figures for them are estimates.
The plan behind these changes is the "Optimization
review" section of the design review document.

## Measuring

| What | How |
|---|---|
| Flight-core cost per control step | `python3 tests/profile/record_flight.py` records every input of a simulated VIO circuit; `build/profile_replay build/flight.bin` replays it and times each step; `valgrind --tool=callgrind build/profile_replay build/flight.bin` counts instructions per function. PC timings are noisy; instruction counts are exact and are what to compare between versions. |
| Control-loop time on the board | Console `loop` / telemetry `SYS.loop_ms` and `SYS.cpu_pct`. `loop max` is the number that matters: it must stay well under 5 ms. |
| Firmware size | CI job "firmware (esp32:esp32:nano_nora)", step "Size report, -Os vs -O2" (also in the run's summary page). |
| Float silently widened to `double` | Host build: `-Wdouble-promotion` on the flight core. CI: the Nano ESP32 build with `-Wdouble-promotion` fails on any finding in our sources. |
| Pi | `$PI` telemetry: `cpu_pct`, `freq_mhz`, `lag_ms`, `dropped`, `temp_c`, `throttled`. |

## Flight controller (ESP32-S3)

**Rules.** The ESP32-S3's floating-point unit is single precision only; a
`double` is computed in software, 10–50 times slower. The flight loop uses
`float` throughout; `double` appears only in ground-only solvers (compass and
pitot calibration sums). Fixed-point maths would gain nothing over the FPU.

| Item | What it does | Measured / expected |
|---|---|---|
| Sleep between cycles | A hardware timer wakes the loop task every 5 ms (40 ms on the ground); the CPU idles in between instead of spinning. | Roughly 20–40 mA less (estimate, to be measured). |
| 160 MHz in flight | 240 MHz only while the loop needs it (`core/cpu_governor.h`): more than half of the period **working** at 160 MHz (waiting for I2C sensors does not count: about 10 % of the time, and a faster clock does not shorten it), or three overruns within a second. Back to 160 MHz after 10 s under 35 %. 80 MHz on the ground. Before, one late cycle kept 240 MHz until the next ground idle. | Console prints each change; `status` shows the load and clock. 160 to 240 MHz is 5 to 17 mA in Espressif's table. |
| Console never waits | The console UART has a 2 KB transmit buffer, and an event line that does not fit is dropped and counted (`status`); it is still in the flight log and the telemetry. Without a buffer, two events in one cycle filled the 128-byte FIFO and print() held the loop. Replies to typed commands always print. `params` (14 KB, 1.2 s at 115200 baud) is refused while armed or waiting for take-off: it outlasted the 1 s watchdog, which reset the board. | - |
| Flight log in PSRAM | Writing or erasing flash pauses code running from flash on **both** cores (a 4 KB erase takes about 45 ms). The log is kept in a 4 MB PSRAM buffer (about 18 minutes) and written to flash only after disarm; the writer task sleeps until there is work. Boards without PSRAM keep a 48 KB buffer (about 13 s per flight). | Removes the periodic ~45 ms control-loop freezes the old streaming writer caused. `log` on the console shows the buffer and anything dropped. |
| Flash partition | The Nano ESP32's default partition table has a FAT data partition labelled `ffat`, not `spiffs`: the log now mounts LittleFS on it. Before, the log silently did not start on that board. | — |
| Integer log formatting | Log lines and events use the same integer number formatter as the radio telemetry instead of `printf("%f")`. | — |
| Telemetry batching (Wi-Fi) | All frames due within 100 ms go out in one UDP packet (up to 1400 bytes); events and command replies are sent at once. | 35–60 packets a second become about 10: less radio-on time. |
| Transmit power (optional) | `wifi txauto on`: 11 dBm instead of 19.5 dBm after 5 s of a strong ground-station signal (above −50 dBm), back to full power at once below −60 dBm. Off by default. | Tens of mA at short range; trades link margin for battery. |
| Sensor rates match the sensors | Barometers 25 Hz (a BMP280 at ×16 oversampling makes about 26 samples a second), INA226 28 Hz (its 16 × 2.2 ms conversion), compasses stay at 50 Hz. | About half as many I2C reads that returned nothing new. |
| Rangefinder | Interrupt polarity read once at start-up (one I2C read per poll instead of two); polled only when its next sample is due; **stopped** above 6 m while climbing, cruising, searching or circling, restarted below 5 m or as soon as the approach begins (`core/range_power.h`; the sensor sees 1.3 m in sunlight, 4 m at best). The flight core is told it is paused (no fault), and flags a fault if it does not deliver within 1 s of restarting. | From about 100 polls a second to about one per sample; 15–20 mA less while it is off (it used to range at 5 Hz up there, about 2 mA, so the gain over the old 5 Hz mode is small). In 40 simulated cold starts at the default 8 m it is on for 39 s of a 116 s flight instead of all of it. |
| Backup compass | Status and data in one 9-byte I2C burst. | One transaction instead of two, 50 times a second. |
| I2C waits | Arduino-ESP32's I2C driver (both the legacy and the IDF 5.4 one) waits on an interrupt, so the task sleeps during a transfer rather than spinning. | Checked in the core's source. |
| Navigation covariance | After every predict and update: forced symmetric, a floor under each variance, correlations kept under 1. | One-hour test flight: covariance stays positive definite (it also did before; this is a guard). Costs about 210 instructions per control step on average, about 0.04 % of the cycle. |

**-Os or -O2.** Arduino builds with `-Os` (smallest code). On the PC the
replayed flight takes 10.7 % fewer instructions at `-O2`, but the flight core
grows 22 % (84 KB to 102 KB). The ESP32 runs code from flash through a 32 KB
instruction cache, so bigger code can be slower even with fewer instructions;
only the board can tell. The default stays `-Os`. To try `-O2`, build with

```bash
arduino-cli compile -b esp32:esp32:nano_nora --build-property "compiler.optimization_flags=-O2" firmware/AircraftControl
```

and compare `loop max` (and `SYS.cpu_pct`) on the bench with the propeller
off, both builds, the same mission. Keep `-O2` only if `loop max` is lower and
the size report shows comfortable room in the 3 MB app partition.

## Pi Zero 2 W

**Rules.** NEON does four floats per instruction against two doubles, and the
Cortex-A53 cannot compute in fp16 (only store it). Pixels and masks stay
8-bit, Basalt's input image 16-bit, Basalt's estimator and patches `float`,
timestamps 64-bit nanoseconds.

| Item | What it does | Measured |
|---|---|---|
| Event-driven loop | Wakes only on a UART byte, a camera frame, the encoder or a Basalt result. | No 10 ms polling. |
| Zero-copy video | The H.264 encoder reads the camera's own buffers; copies only if the kernel refuses. | 27 MB/s less memcpy at 720p20. |
| Blade mask | One pass reading the camera buffer, rows without a blade copied whole; one test per pixel without short-circuit branches. | PC: 35 % faster than copy-then-mask; then 7 % fewer instructions and 38 % fewer branches on a realistic frame (18 % and 62 % with blades on every row). A fully branch-free version was measured too and rejected: 74 % fewer branches but 14 % more instructions, a loss on an in-order core. |
| Buffer pools | Basalt's 180 KB input images and its IMU samples come from pools, reused once Basalt lets go. The heap threshold is fixed at 4 MB (`mallopt`) so frame-sized blocks never go back to the kernel. | Measured on the PC, glibc already reuses such blocks after the first frame (0 page faults per frame), so the gain is determinism, not speed. |
| Recorder | A ring of 8 preallocated frame slots and IMU written in 4 KB batches; a slow card drops frames (counted) instead of stalling. | — |
| Single-precision Basalt | Basalt's own default; the double templates are not built. The starting weight is lowered to 10⁴ for it ([vio.md](vio.md), "Our Basalt"). | Half the build. On a PC the two take the same time; four floats per NEON instruction against two doubles is the reason on the Pi, not measured yet. |
| Thread placement | Main loop, recorder and camera threads on core 0 (with the UART and camera interrupts), Basalt's tracking on core 1, its estimator and workers on cores 2–3 (`pin_threads`). | — |
| Heat | At 75 °C (`thermal_step_c`) VIO drops to light settings and the camera to 15 fps, before the Pi's firmware halves the clock at 80 °C; back above 70 °C. `$PI.mode` bit 4 shows it, the flight computer logs "Pi hot", the ground station shows a caution. | — |
| Under-voltage | The Pi's under-voltage flag becomes a flight-computer event ("Pi under-voltage") and a ground-station caution. | — |
| Frame skip (not on) | `vio_skip_frames 2` tracks every frame but runs the estimator on every second one (Basalt `optical_flow_skip_frames`). Off until replayed flights show tracking holds in hard turns. | — |

## Ground station

| Item | What it does |
|---|---|
| Every frame to the graphs | The server sends the browser every telemetry frame received since the last update (`recent`), placed in time by the aircraft's own `t_ms`. Before, only the newest value of each type went out 20 times a second, so about 20 % of the 25 Hz attitude samples never reached the graphs. |
| Ring-buffer history | Graph history in fixed typed-array rings instead of arrays with `push` + `shift` (which copied up to 3,000 points per sample). |
| Drawing | 10 Hz on `requestAnimationFrame`: nothing is drawn while the tab is hidden. |
