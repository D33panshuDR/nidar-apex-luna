#!/usr/bin/env bash
# nidar_pipeline alone, live: camera + Pixhawk + detection + capture-time pose, publishing per-frame datagrams for
# rs_air (docs/reference/protocol.md section 5). For a flight use run_scout.sh (pipeline + rs_air together).
# Usage: uav/edge/run_live.sh [duration_s=0 (until Ctrl-C)] [engine=leaf-s-640x384] [extra nidar_pipeline args...]
# Env: MAV_DEV (Pixhawk link for the pose; default: the first Pixhawk USB port), PUBLISH (default 127.0.0.1:14600; set
#      it empty to turn publishing off), RECORD=1 (also save raw video + per-frame times + full-rate pose log),
#      STREAM=HOST:PORT (low-bandwidth video to the GCS Streams tab: port = 5600 + the drone's sysid; default off),
#      STREAM_OPTS="--stream-size 320x180 --stream-fps 5 --stream-kbps 40" (the defaults, about 71 kbit/s on the wire).
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$PATH:/usr/local/cuda/bin"
dur="${1:-0}"; name="${2:-leaf-s-640x384}"; shift $(( $# > 2 ? 2 : $# )) || true
engine="models/engines/$name-fp16.engine"
[ -f "$engine" ] || { echo "missing $engine -- build it: make -C uav/edge engine ENGINE=$name" >&2; exit 1; }
out="../../runs/edge/live/run-$(date +%Y%m%d-%H%M%S)"; mkdir -p "$out/prev"
# Keep the newest 10 runs only: a pipeline that restarts (supervised by rs_air) makes a folder each time.
ls -1dt ../../runs/edge/live/run-* 2>/dev/null | tail -n +11 | xargs -r rm -rf
publish="${PUBLISH-127.0.0.1:14600}"
extra=()
if [ -n "${RECORD:-}" ]; then extra+=(--record "$out/raw"); fi
if [ -n "${MAV_DEV:-}" ]; then extra+=(--mavlink-device "$MAV_DEV"); fi
if [ -n "$publish" ]; then extra+=(--publish-udp "$publish"); fi
if [ -n "${STREAM:-}" ]; then
  # shellcheck disable=SC2206 # STREAM_OPTS is a list of options
  extra+=(--stream "$STREAM" ${STREAM_OPTS:-})
fi
echo "output: $(cd "$out" && pwd)"
exec build/nidar_pipeline --model "$engine" --camera --mavlink --workers 2 --graph \
  --duration "$dur" --output "$out/summary.json" --jsonl "$out/frames.jsonl" \
  --preview-dir "$out/prev" --preview-every 300 "${extra[@]}" "$@"
