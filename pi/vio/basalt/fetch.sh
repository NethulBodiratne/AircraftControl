#!/bin/sh
# Gets the exact sources the plane's Basalt is built from into pi/vio/ext and
# applies plane.patch. The commits are pinned: a build next year is the same
# program. What the patch changes is written at its places ("Plane:") and in
# docs/vio.md.
#   sh pi/vio/basalt/fetch.sh [folder]
set -e
here=$(cd "$(dirname "$0")" && pwd)
ext=${1:-$here/../ext}
mkdir -p "$ext"
get() {  # name url commit
  if [ ! -d "$ext/$1/.git" ]; then
    git init -q "$ext/$1"
    git -C "$ext/$1" remote add origin "$2"
  fi
  if [ "$(git -C "$ext/$1" rev-parse -q --verify HEAD || true)" != "$3" ]; then
    git -C "$ext/$1" fetch -q --depth 1 origin "$3"
    git -C "$ext/$1" checkout -q -f "$3"
  fi
}
get basalt https://github.com/VladyslavUsenko/basalt-mirror.git 0f3b2b52c807f70ff4e2973ce253c73329eea7bc
get basalt-headers https://github.com/VladyslavUsenko/basalt-headers-mirror.git b7f915b195c87c8373bf93f97a0710bcdaffd718
get sophus https://github.com/strasdat/Sophus.git d0b7315a0d90fc6143defa54596a3a95d9fa10ec
get magic_enum https://github.com/Neargye/magic_enum.git dfb82b30f6e4ed5b7233a9ca026b7c22b284b3b3
get opengv https://github.com/laurentkneip/opengv.git 91f4b19c73450833a40e463ad3648aae80b3a7f3
git -C "$ext/basalt" checkout -q -f .
git -C "$ext/basalt" apply "$here/plane.patch"
echo "sources ready in $ext"
