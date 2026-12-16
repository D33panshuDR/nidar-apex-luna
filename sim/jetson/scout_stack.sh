#!/usr/bin/env bash
# Drone side of the Jetson SITL test, run ON the Jetson from the repository root (sim/run_jetson_e2e.py starts it
# over ssh; you can also run it by hand). The GCS (rs_core, rs_mission) runs on the GCS laptop.
#
#   sim/jetson/scout_stack.sh --gcs-host GCS_IP [--detector fake|real] [--vehicles S1,D1,D2]
#                             [--images DIR] [--engine NAME] [--air-config DIR] [--run DIR] [--fake-args "..."]
#
# Starts, all logging to <run>/:
#   ArduCopter SITL per vehicle (sim/sitl_fleet.py --via-air): SERIAL0 tcp:5760+10i for rs_air,
#                                                          SERIAL1 tcp:5762+10i for the detector's pose link
#   rs_air per vehicle, bridging SITL <-> rs_core on --gcs-host like mavlink-router on the real drone
#   the scout's detector (S1 = first vehicle):
#     fake: sim/fake_pipeline.py: SITL pose -> simulated people (sim_targets) -> pipeline datagrams
#     real: uav/edge/build/nidar_pipeline: TensorRT on --images (looped), pose from SITL over TCP -> datagrams
#     supervised: none of the above: rs_air runs the real pipeline on the camera when the GCS Start button is pressed
# Ctrl+C (or SIGTERM / SIGHUP from a closed ssh session) stops everything.
set -euo pipefail
cd "$(dirname "$0")/../.."
ROOT="$PWD"

fake_args=""; gcs_host=""; detector="fake"; vehicles="S1"; images=""; engine="leaf-s-640x384"; air_cfg="sim/jetson"
run="runs/jetson-$(date +%Y%m%d-%H%M%S)"; ardupilot="${RS_ARDUPILOT:-$HOME/sitl47/ardupilot}"
while [ $# -gt 0 ]; do
  case "$1" in
    --gcs-host) gcs_host="$2"; shift 2;;
    --detector) detector="$2"; shift 2;;
    --vehicles) vehicles="$2"; shift 2;;
    --images) images="$2"; shift 2;;
    --engine) engine="$2"; shift 2;;
    --air-config) air_cfg="$2"; shift 2;;
    --run) run="$2"; shift 2;;
    --fake-args) fake_args="$2"; shift 2;;
    --ardupilot) ardupilot="$2"; shift 2;;
    *) echo "unknown argument: $1" >&2; exit 2;;
  esac
done
[ -n "$gcs_host" ] || { echo "--gcs-host is required (the GCS laptop's address)" >&2; exit 2; }
case "$detector" in fake|real|supervised) ;; *) echo "--detector must be fake, real or supervised" >&2; exit 2;; esac
[ "$detector" = supervised ] && [ "$air_cfg" = "sim/jetson" ] && air_cfg="sim/jetson/supervised"
if [ "$detector" = real ]; then
  [ -d "$images" ] || { echo "--detector real needs --images DIR (JPEGs of the camera size in $air_cfg/air.yaml)" >&2; exit 2; }
  [ -x uav/edge/build/nidar_pipeline ] || { echo "build the pipeline first: make -C uav/edge build" >&2; exit 2; }
  [ -f "uav/edge/models/engines/$engine-fp16.engine" ] || { echo "missing engine: make -C uav/edge engine ENGINE=$engine" >&2; exit 2; }
fi
stale=$(pgrep -x nidar_pipeline | tr '\n' ' ' || true)
if [ -n "$stale" ]; then
  echo "a nidar_pipeline is already running here (pid $stale): it would send frames to the same port. Stop it first (pkill -x nidar_pipeline)." >&2
  exit 1
fi
busy=$(ss -ltn 2>/dev/null | grep -oE ':(57[6-9][0-9])\b' | sort -u | tr '\n' ' ' || true)
if [ -n "$busy" ]; then
  echo "SITL TCP ports already in use ($busy): another SITL is running here. Stop it first (pkill -f arducopter)." >&2
  exit 1
fi
PIXI="${PIXI:-$HOME/.pixi/bin/pixi}"
PY=("$PIXI" run -e air --frozen python)
export PYTHONPATH="$ROOT/py:$ROOT/shared/py:$ROOT/uav"
mkdir -p "$run/logs"
echo "run directory $ROOT/$run"

pids=()
cleanup() {
  trap - EXIT INT TERM HUP
  echo "stopping drone side..."
  for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || kill -TERM "$p" 2>/dev/null || true; done
  sleep 2
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null || kill -KILL "$p" 2>/dev/null || true; done
  # Last resort: the preflight above guarantees any nidar_pipeline / arducopter here is ours.
  pkill -KILL -x nidar_pipeline 2>/dev/null || true
  pkill -KILL -f "[b]in/arducopter" 2>/dev/null || true
}
trap cleanup EXIT INT TERM HUP
start() {  # name, command...: own process group, log to <run>/logs/<name>.log
  local name="$1"; shift
  setsid "$@" > "$run/logs/$name.log" 2>&1 < /dev/null &
  pids+=("$!")
  echo "started $name (pid $!)"
}

start sitl "${PY[@]}" sim/sitl_fleet.py --config config --only "$vehicles" --via-air --gcs-host "$gcs_host" \
  --ardupilot "$ardupilot" --workdir "$ROOT/$run/sitl"   # absolute: each SITL runs inside its own workdir
for _ in $(seq 1 60); do [ -f "$run/sitl/fleet.json" ] && break; sleep 0.5; done
[ -f "$run/sitl/fleet.json" ] || { echo "SITL did not start; see $run/logs/sitl.log" >&2; exit 1; }
sleep 2  # SITL opens its TCP ports shortly after start

first=""
while IFS=' ' read -r cs fc gcs; do
  [ -n "$first" ] || first="$cs"
  start "air-$cs" "${PY[@]}" -m rs_air --callsign "$cs" --fc "$fc" --gcs "$gcs" --config config \
    --air-config "$air_cfg" --state-dir "$run/air-state/$cs" --log-dir "$run/logs"
done < <("${PY[@]}" -c "import json,sys; [print(v['callsign'], v['fc'], v['gcs']) for v in json.load(open(sys.argv[1]))]" "$run/sitl/fleet.json")

# The scout's detector gets its own MAVLink link on the scout's SERIAL1 (tcp 5762 for SITL instance 0), like
# nidar_pipeline's own USB link to the Pixhawk on the real drone.
listen=$("${PY[@]}" -c "from rs_common.config import load_air; from pathlib import Path; print(load_air(Path('$air_cfg')).survey.pipeline_listen)")
if [ "$detector" = supervised ]; then
  :   # no detector process: rs_air starts and stops nidar_pipeline when the GCS says so (survey.supervise_pipeline)
elif [ "$detector" = fake ]; then
  # shellcheck disable=SC2086 # $fake_args is a list of options
  start detector "${PY[@]}" sim/fake_pipeline.py --fc tcp:127.0.0.1:5762 --config config --air-config "$air_cfg" --to "$listen" $fake_args
else
  start detector uav/edge/build/nidar_pipeline --model "uav/edge/models/engines/$engine-fp16.engine" \
    --images-dir "$images" --repeat 100000 --decoders 2 --workers 2 \
    --mavlink-device tcp:127.0.0.1:5762 --publish-udp "$listen" --output "$run/pipeline-summary.json"
fi
echo "drone side up ($vehicles, detector $detector, scout $first). Ctrl+C to stop."
while true; do
  for p in "${pids[@]}"; do
    if ! kill -0 "$p" 2>/dev/null; then echo "a drone-side process (pid $p) exited; see $run/logs/" >&2; exit 1; fi
  done
  sleep 2
done
