#!/bin/sh
# Builds aircraft-vio for the Pi Zero 2 W (64-bit Raspberry Pi OS, Bookworm)
# on a PC, in an arm64 container: the Pi Zero's 512 MB of RAM is too little
# to compile Basalt. Needs Docker with arm64 emulation, set up once with:
#   docker run --privileged --rm tonistiigi/binfmt --install arm64
#
#   sh scripts/build-pi.sh            # with Basalt (slow: hours under emulation)
#   sh scripts/build-pi.sh --no-vio   # recording only (minutes)
# Result: pi/vio/build-arm64/aircraft-vio. Copy it to the Pi and run
# scripts/setup-pi.sh there.
set -e
cd "$(dirname "$0")/../../.."   # repo root
BASALT=ON
[ "$1" = "--no-vio" ] && BASALT=OFF

docker run --rm --platform linux/arm64 -e BASALT=$BASALT -v "$PWD":/src -w /src/pi/vio debian:bookworm sh -c '
  set -e
  apt-get update -q
  apt-get install -y -q --no-install-recommends build-essential cmake ninja-build git curl zip unzip tar \
    pkg-config ca-certificates python3 libcamera-dev autoconf automake libtool \
    libgl1-mesa-dev libglu1-mesa-dev libx11-dev libxrandr-dev libxi-dev libxxf86vm-dev libudev-dev libusb-1.0-0-dev
  TOOLCHAIN=""
  if [ "$BASALT" = ON ]; then
    if [ ! -d ext/basalt ]; then
      mkdir -p ext
      git clone --recursive https://github.com/VladyslavUsenko/basalt-mirror.git ext/basalt
    fi
    # Basalt gets its dependencies from its own vcpkg manifest, as its README builds it.
    export VCPKG_FORCE_SYSTEM_BINARIES=1
    [ -x ext/basalt/thirdparty/vcpkg/vcpkg ] || ext/basalt/thirdparty/vcpkg/bootstrap-vcpkg.sh -disableMetrics
    TOOLCHAIN="-DCMAKE_TOOLCHAIN_FILE=/src/pi/vio/ext/basalt/thirdparty/vcpkg/scripts/buildsystems/vcpkg.cmake -DVCPKG_MANIFEST_DIR=/src/pi/vio/ext/basalt"
  fi
  cmake -S . -B build-arm64 -G Ninja -DCMAKE_BUILD_TYPE=Release -DWITH_BASALT=$BASALT \
    -DBASALT_DIR=/src/pi/vio/ext/basalt -DBUILD_TESTS=OFF -DCMAKE_CXX_FLAGS=-mcpu=cortex-a53 $TOOLCHAIN
  cmake --build build-arm64 --target aircraft-vio
'
echo "built pi/vio/build-arm64/aircraft-vio"
