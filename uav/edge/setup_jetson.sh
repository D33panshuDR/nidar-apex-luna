#!/usr/bin/env bash
# One-time (and after every update) setup of a scout's Jetson, run ON the Jetson from a clone of this repository:
#   uav/edge/setup_jetson.sh [--engines "leaf-s-640x384 ..."]
# No sudo needed. It
#   1. installs pixi in ~/.pixi/bin if missing (static binary; works on JetPack 4.6 / glibc 2.27),
#   2. installs rs_air's slim `air` environment (Python 3.12) and generates the MAVLink dialect,
#   3. builds nidar_pipeline and its tests with JetPack's CUDA/TensorRT, and runs the unit tests,
#   4. builds missing TensorRT engines (default: leaf-s-640x384; ~15 min each; run nothing else meanwhile).
set -euo pipefail
cd "$(dirname "$0")/../.."
engines="leaf-s-640x384"
if [ "${1:-}" = "--engines" ]; then engines="$2"; fi
PIXI="$HOME/.pixi/bin/pixi"
if [ ! -x "$PIXI" ]; then
  echo "== installing pixi"
  mkdir -p "$HOME/.pixi/bin"
  tmp="$(mktemp -d)"
  wget -q -O "$tmp/pixi.tgz" "https://github.com/prefix-dev/pixi/releases/latest/download/pixi-$(uname -m)-unknown-linux-musl.tar.gz"
  tar xzf "$tmp/pixi.tgz" -C "$HOME/.pixi/bin"
fi
echo "== rs_air environment"
"$PIXI" install -e air
"$PIXI" run -e air mavlink-py
echo "== nidar_pipeline"
make -C uav/edge build
make -C uav/edge test
for e in $engines; do
  echo "== engine $e"
  make -C uav/edge engine ENGINE="$e"
done
echo "Done. Fly: uav/edge/run_scout.sh --callsign S1 --fc ... (see docs/how-to/fly-the-scout-detector.md)"
