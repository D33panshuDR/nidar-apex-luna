#!/usr/bin/env bash
# Copy this repository to a scout's Jetson and set it up there (uav/edge/setup_jetson.sh). Run from the GCS laptop.
#   tools/deploy_jetson.sh USER@JETSON_IP [--key ~/.ssh/KEY] [--engines "leaf-s-640x384"]
# Copies the working tree (not .git, build outputs, runs, pixi environments or the GCS UI). Engines are built on the
# device (they are specific to its GPU and TensorRT version) and survive later deploys.
set -euo pipefail
host="${1:?usage: tools/deploy_jetson.sh user@host [--key FILE] [--engines \"...\"]}"; shift
key=""; engines="leaf-s-640x384"
while [ $# -gt 0 ]; do
  case "$1" in
    --key) key="$2"; shift 2;;
    --engines) engines="$2"; shift 2;;
    *) echo "unknown argument: $1" >&2; exit 2;;
  esac
done
ssh_cmd=(ssh)
if [ -n "$key" ]; then ssh_cmd+=(-i "$key" -o IdentitiesOnly=yes); fi
root="$(cd "$(dirname "$0")/.." && pwd)"
rsync -az --delete -e "${ssh_cmd[*]}" \
  --exclude .git --exclude .pixi --exclude 'build/' --exclude 'runs/' --exclude sim_runs \
  --exclude 'uav/edge/build/' --exclude 'uav/edge/models/engines/' --exclude gcs/ui --exclude __pycache__ \
  --exclude 'shared/py/rs_common/dialect/' --exclude 'py/rs/' \
  "$root/" "$host:nidar-apex-luna/"
"${ssh_cmd[@]}" "$host" "cd nidar-apex-luna && uav/edge/setup_jetson.sh --engines \"$engines\""
