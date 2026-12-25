#!/bin/sh
# Builds the Pi's programs inside a debian:bookworm arm64 container (the same
# libraries as Raspberry Pi OS Bookworm, 64-bit). Called by build-pi.sh and by
# the "pi-binary" job of the CI; run from the repository's root.
#   sh pi/vio/scripts/container-build.sh [--no-vio]
set -e
BASALT=ON
[ "$1" = "--no-vio" ] && BASALT=OFF
export DEBIAN_FRONTEND=noninteractive
apt-get update -q
apt-get install -y -q --no-install-recommends ca-certificates curl gpg
# libcamera must be Raspberry Pi's own, not Debian's: the names of its files
# (and the camera support) differ.
if [ ! -f /etc/apt/sources.list.d/raspi.list ]; then
  curl -fsSL https://archive.raspberrypi.com/debian/raspberrypi.gpg.key | gpg --dearmor > /usr/share/keyrings/raspi.gpg
  echo "deb [signed-by=/usr/share/keyrings/raspi.gpg] http://archive.raspberrypi.com/debian/ bookworm main" > /etc/apt/sources.list.d/raspi.list
  apt-get update -q
fi
apt-get install -y -q --no-install-recommends build-essential cmake ninja-build git pkg-config libcamera-dev \
  libeigen3-dev libtbb-dev libfmt-dev nlohmann-json3-dev libcereal-dev \
  libopencv-core-dev libopencv-imgproc-dev libopencv-features2d-dev libopencv-calib3d-dev libopencv-imgcodecs-dev
if [ $BASALT = ON ]; then
  git config --global --add safe.directory '*'
  sh pi/vio/basalt/fetch.sh
fi
# The Pi Zero 2 W's Cortex-A53, named: "native" would be the build machine's.
cmake -S pi/vio -B pi/vio/build-arm64 -G Ninja -DCMAKE_BUILD_TYPE=Release -DWITH_BASALT=$BASALT -DBASALT_TOOLS=$BASALT \
  -DBASALT_ARCH=-mcpu=cortex-a53 -DCMAKE_CXX_FLAGS=-mcpu=cortex-a53
cmake --build pi/vio/build-arm64
out=pi/vio/build-arm64/pi
rm -rf $out
mkdir -p $out/scripts $out/config $out/systemd $out/tools
cp pi/vio/build-arm64/aircraft-vio $out/
[ $BASALT = ON ] && cp pi/vio/build-arm64/basalt/calibrate pi/vio/build-arm64/replay $out/
cp pi/vio/scripts/setup-pi.sh $out/scripts/
cp pi/vio/config/aircraft-vio.conf $out/config/
cp pi/vio/systemd/aircraft-vio.service $out/systemd/
cp pi/vio/tools/make_grid.py $out/tools/
strip $out/aircraft-vio
echo "for the Pi: $out (copy the folder over, then: sudo sh scripts/setup-pi.sh)"
