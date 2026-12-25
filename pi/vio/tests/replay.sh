#!/bin/sh
# The camera navigation from end to end on drawn pictures (tools/synth.cpp):
# the calibration must find the true values, and a flight must come out right
# with that calibration, also when VIO has to start again in the air.
#   sh replay.sh BUILD_FOLDER truth.csv      (truth.csv: sim/sil.py --truth)
set -e
b=$1
truth=$2
here=$(cd "$(dirname "$0")/.." && pwd)
w=$(mktemp -d)
trap 'rm -rf "$w"' EXIT
mount="--fx 182 --readout 17 --offset 6 --mount 1,-2,0.7 --mount2 0.8,-1.5,2"

echo "== calibration: an A4 grid, 45 s of moving"
python3 "$here/tools/make_grid.py" --paper A4 --cols 4 --rows 3 --out "$w/grid" --pgm 5
"$b/synth" calib "$w/grid.pgm" 0.297 0.21 "$w/calib" $mount --seconds 45 --seed 3
"$b/basalt/calibrate" "$w/calib" "$w/grid.json" --out "$w" --truth "$w/calib/camera.json"
rm -rf "$w/calib"

echo "== the flight's pictures"
"$b/synth" flight "$truth" "$w/flight" $mount --seed 2
# The flight's IMUs have zeros of their own: like the real ones after another
# power-up, only smaller for the accelerometer. The calibration's gyro zero is
# corrected at the first movement, its accelerometer zero must be this flight's.
fly() {
  echo "== $*"
  timeout 300 "$b/replay" "$w/flight" "$w/fly.json" --backup "$w/fly-backup.json" --baro --baro-off 0.3 "$@" | grep -E "started|part|speed|CPU|PASS|FAIL"
}
python3 "$here/tests/flight_calib.py" "$truth" "$w/calib.json" "$w/fly.json" "$w/calib-backup.json" "$w/fly-backup.json"
cp "$w/calib.json.camera" "$w/fly.json.camera"
ok=0
fly --max-drift 12 || ok=1
fly --fail-imu 40 --max-drift 18 || ok=1
fly --restart 30 --max-drift 18 || ok=1
fly --crash 40 --max-drift 18 || ok=1
exit $ok
