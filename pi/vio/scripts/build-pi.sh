#!/bin/sh
# Builds the Pi's programs on your own PC, in an arm64 container (the Pi
# Zero's 512 MB of RAM is too little to compile Basalt). Usually not needed:
# every push builds the same on GitHub, on an ARM machine; take the artifact
# "pi-vio" of the CI run (Actions, the run, Artifacts).
#
# Needs Docker. On an Intel/AMD PC with arm64 emulation, set up once with:
#   docker run --privileged --rm tonistiigi/binfmt --install arm64
# and about an hour or two; on an ARM Mac or PC some minutes.
#
#   sh scripts/build-pi.sh            # everything
#   sh scripts/build-pi.sh --no-vio   # recording only
# Result: pi/vio/build-arm64/pi.
set -e
cd "$(dirname "$0")/../../.."   # repo root
docker run --rm --platform linux/arm64 -v "$PWD":/src -w /src debian:bookworm sh pi/vio/scripts/container-build.sh "$@"
