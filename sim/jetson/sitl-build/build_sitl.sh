#!/usr/bin/env bash
# Build ArduCopter SITL on a Jetson for the Jetson SITL test (sim/run_jetson_e2e.py). No sudo.
#   sim/jetson/sitl-build/build_sitl.sh [DEST=~/sitl] [TAG=Copter-4.7.3]     (about 1 h on a Jetson Nano)
# TAG must match the firmware on the drones (the scouts' Pixhawk 6C: ArduCopter 4.7.3): the GCS
# writes 4.7 parameter names (WP_SPD, RTL_ALT_M) that older firmware ignores.
# JetPack 4.6 has no pip and its gcc 7.5 cannot compile ArduPilot 4.5, so the Python tools and GCC 12 (glibc 2.17
# sysroot) come from the pixi manifest next to this script. libstdc++/libgcc are linked statically, so the binary
# runs outside the pixi environment. Result: DEST/ardupilot/build/sitl/bin/arducopter (scout_stack.sh's default).
set -euxo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
dest="${1:-$HOME/sitl}"
tag="${2:-Copter-4.7.3}"
PIXI="${PIXI:-$HOME/.pixi/bin/pixi}"
mkdir -p "$dest"
cp "$here/pixi.toml" "$dest/pixi.toml"
cd "$dest"
"$PIXI" install
[ -d ardupilot ] || git clone --depth 1 --branch "$tag" --recurse-submodules --shallow-submodules \
  https://github.com/ArduPilot/ardupilot.git
cd ardupilot
"$PIXI" run --manifest-path "$dest/pixi.toml" bash -c 'export CC=$CONDA_PREFIX/bin/aarch64-conda-linux-gnu-gcc \
  CXX=$CONDA_PREFIX/bin/aarch64-conda-linux-gnu-g++ LDFLAGS="-static-libstdc++ -static-libgcc"
  ./waf configure --board sitl && ./waf -j3 copter'
ls -la build/sitl/bin/arducopter
