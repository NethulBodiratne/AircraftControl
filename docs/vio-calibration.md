# Calibrating the camera and the IMUs

The camera navigation needs to know, for this very plane: how the lens bends
the picture, how the camera is turned and placed against each IMU, how far the
camera's clock is off, and what the accelerometers read at rest. One recording
of about a minute gives all of it, for the main and the backup IMU.

Do it once when the camera and the flight computer are in their final places,
and again after anything there was moved, after a hard landing, or after
changing `sensor_*`, `width`/`height`, `video*`, `lens_position` or `hdr` in
`aircraft-vio.conf` (the program compares them with the calibration and
refuses to run VIO with one made for other settings). It is a bench job;
nothing is ever laid out at the field.

**How much it matters.** On drawn flights ([vio.md](vio.md), "How accurate"), an
accelerometer whose rest reading was not calibrated (off by 0.1 m/s², which is
good for a chip as it comes) made the speed estimate run away within a minute.

## What you need

* A printed grid. A4 is enough:

  ```bash
  python3 pi/vio/tools/make_grid.py --paper A4 --cols 4 --rows 3
  ```

  Print `grid-A4.pdf` at 100 % ("actual size", not "fit to page") on matt
  paper and glue it onto something flat and stiff (glass, a cupboard door).
  Measure the black edge of one tag with a ruler, to 0.1 mm if you can
  (measure over several tags and divide). Keep `grid-A4.json`.
* Good, even light, so that the exposures stay short.
* The Pi with its program installed ([vio.md](vio.md), "Pi program"), the plane on
  battery or bench supply, **propeller off**.

## Recording

1. Fix the grid upright. The plane is what moves.
2. Let it stand still for a few minutes with the power on: the IMUs warm up.
3. On the flight computer's console: `pi calib`. The Pi starts recording within
   a second or two (`vio` on the console shows `recording`), into
   `/home/pi/calibration/<date-time>`.
4. Hold the plane 25–35 cm from the grid (A4; about 50 cm for A3), camera towards
   it, and move it for 45–60 s, smoothly but briskly, the grid always in view:
   * turn it about each axis in turn: nose up and down, left and right, roll
     to about 25° both ways;
   * push it to and fro, side to side, up and down, about 5–10 cm, once or twice a second;
   * bring the grid into every corner of the picture.
5. `pi calib` again ends it (it ends by itself after 3 minutes, or when you arm).

## Working it out

On the Pi itself (some minutes; the pictures need not be copied):

```bash
aircraft-calibrate /home/pi/calibration/20261225-141500 grid-A4.json --tag-mm 44.8 --out /home/pi/aircraft-vio
sudo systemctl restart aircraft-vio
```

or on a PC with `calibrate` from a build with `-DBASALT_TOOLS=ON`. It prints what
it finds and checks it. If something is not good enough it says what to do
better and **writes nothing**. Good values:

| Printed | Good | Otherwise |
|---|---|---|
| parts of the picture covered | 34 of 40 or more | bring the grid into the corners |
| corners off by | under 0.3 pixels | grid not flat, blurred pictures (light), moved too fast |
| camera ahead / right / above of the IMU | what a ruler says, within 1–2 cm | wrong `--tag-mm`, or an axis setting in the firmware |
| tilted, rolled | what you see, within a degree or two | the same |
| pictures behind / ahead of the IMU's clock | under 30 ms | — |
| first to last row | about 15–20 ms in the full-field mode | — |
| the two IMUs against each other | a few degrees | above 10° it is refused: an axis is mapped wrongly |

Three files come out: `calib.json` (main IMU), `calib-backup.json` (backup IMU) and
`calib.json.camera` (the camera settings it is good for, and the measured
read-out time). Without `calib-backup.json` the backup IMU is taken as mounted
exactly like the main one.

Check it: arm with the propeller off (`vio` shows the Pi ready), and replay the
first flights:

```bash
aircraft-replay /home/pi/flights/<flight> /home/pi/aircraft-vio/calib.json --out track.csv
```

(A replay has no flight computer beside it, so no height: its scale is as loose as
"no height" in the accuracy table. `vio.csv` in the flight's folder is what the
plane itself worked out.)

## How well it finds the truth

`tools/synth.cpp` draws such a recording for a camera whose values are known, with
a rolling shutter, noise and gyro and accelerometer errors like the real parts'.
The CI does it with every push (limits in brackets):

| | A4 grid, 45 s | A3 grid, 60 s | Limit |
|---|---|---|---|
| Camera turned against the IMU | 0.01° | 0.06° | 0.2° |
| Camera's place | 0.1 mm | 0.3 mm | 10 mm |
| Lens, worst place in the picture | 0.3 pixels | 0.35 pixels | 1 pixel |
| Camera clock | under 0.05 ms | under 0.05 ms | 1 ms |
| Gyro zero | 0.01 °/s | 0.01 °/s | 0.05 °/s |
| Accelerometer zero | 0.003 m/s² | 0.004 m/s² | 0.05 m/s² |

A real grid is not perfectly flat, real pictures blur and a real lens is not
exactly the model: expect several times these errors.

## The gyro's zero before every flight

This is done by the flight computer at every power-up and with `calib`
(`core/gyro_cal.h`), not here. The plane must stand still for 2 s. What counts as
still:

* the gyro reads the same in the first and the second half of the 2 s (0.23 °/s)
  and is quiet;
* gravity comes from the same side (a turn of 0.3 °/s about any axis but the
  vertical shows);
* the compass has not moved (1.1°);
* without a compass, a zero of more than 2 °/s has to come out the same twice.

Before, anything under 8.6 °/s passed, so a plane being turned slowly while it
calibrated took that turn for its zero. If wind keeps rocking it, the limits
widen step by step after several failures so that it does finish. While it waits
on the ground the zero is taken again every 2 quiet seconds and follows the gyro
as it warms up.
