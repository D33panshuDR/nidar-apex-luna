#!/usr/bin/env bash
# MANUAL MODE: the pipeline runs from the moment you start this script, until you stop it. The normal way is the GCS
# Start/Stop button: run only rs_air (config/scout/air.yaml has survey.supervise_pipeline: true) and press Start in the
# GCS: python -m rs_air --callsign S1 --fc ... --gcs ... --air-config config/scout (pixi run -e air air ...).
# This script is for bench work without a GCS. It starts nidar_pipeline (camera + Pixhawk USB -> detections +
# capture-time pose) and rs_air (survey role: geotag -> track -> RS_TARGET_REPORT) and stops both on Ctrl-C / SIGTERM.
#
#   uav/edge/run_scout.sh --callsign S1 --fc /dev/ttyTHS1 --fc-baud 921600 --gcs 192.168.1.10:14551   # bridge
#   uav/edge/run_scout.sh --callsign S1 --fc udpin:127.0.0.1:14560                                    # mavlink-router
#
# The arguments are rs_air's (its FC link and, in bridge mode, the GCS). The pipeline reads the Pixhawk on its own
# USB link (MAV_DEV to change it). ENGINE=leaf-s-640x384 (default). CAM_ARGS: camera options (default: the AR0234
# on CSI, 1920x1200@30, no flip; a USB camera: "--cam-device /dev/video0 --cam-width 1280 --cam-height 720"). AIR_CONFIG: directory with air.yaml (default config/scout); it must set
# survey.detector: pipeline and the camera size. Logs: runs/edge/live/ and runs/air-logs/.
# Video to the GCS Streams tab (reference quality, about 71 kbit/s: 320x180 at 5 fps): sent automatically to the host of --gcs, port
# 5600 + the drone's sysid. STREAM=HOST:PORT to choose, STREAM=off to turn it off, STREAM_OPTS to change size/fps/rate.
set -euo pipefail
cd "$(dirname "$0")/../.."
ROOT="$PWD"
ENGINE="${ENGINE:-leaf-s-640x384}"
CAM_ARGS="${CAM_ARGS:---cam-width 1920 --cam-height 1200 --cam-fps 30 --cam-flip 0}"   # Arducam AR0234 on CSI
AIR_CONFIG="${AIR_CONFIG:-config/scout}"
PIXI="${PIXI:-$HOME/.pixi/bin/pixi}"
if [ $# -eq 0 ]; then sed -n '2,14p' "$0"; exit 2; fi

# Default video destination: the host of --gcs, UDP port 5600 + the sysid of --callsign (the UI's Streams tab).
if [ -z "${STREAM:-}" ]; then
  gcs_arg=""; cs_arg=""; prev=""
  for a in "$@"; do
    [ "$prev" = "--gcs" ] && gcs_arg="$a"
    [ "$prev" = "--callsign" ] && cs_arg="$a"
    prev="$a"
  done
  if [ -n "$gcs_arg" ] && [ -n "$cs_arg" ]; then
    sysid=$(PYTHONPATH="$ROOT/shared/py" "$PIXI" run -e air --frozen python -c \
      "import sys; from pathlib import Path; from rs_common.config import load_fleet; print(load_fleet(Path('config')).by_callsign(sys.argv[1]).sysid)" "$cs_arg" 2>/dev/null | tail -1)
    [ -n "$sysid" ] && STREAM="${gcs_arg%:*}:$((${RS_VIDEO_BASE_PORT:-5600} + sysid))"
  fi
fi
[ "${STREAM:-}" = "off" ] && STREAM=""
export STREAM

# shellcheck disable=SC2086 # CAM_ARGS is a list of arguments
setsid uav/edge/run_live.sh 0 "$ENGINE" $CAM_ARGS &
pipe=$!
stop() {
  trap - EXIT INT TERM HUP
  kill -INT -- "-$pipe" 2>/dev/null || true
  kill -TERM "${air:-0}" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap stop EXIT INT TERM HUP
PYTHONPATH="$ROOT/py:$ROOT/shared/py:$ROOT/uav" "$PIXI" run -e air --frozen python -m rs_air --config config \
  --air-config "$AIR_CONFIG" --no-supervise-pipeline "$@" &
air=$!
wait -n "$pipe" "$air" || true
echo "run_scout: a process exited; stopping the other" >&2
