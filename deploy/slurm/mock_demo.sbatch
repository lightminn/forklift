#!/bin/bash
#SBATCH --job-name=mock_demo
#SBATCH --partition=compute
#SBATCH --cpus-per-task=8
#SBATCH --mem=6G
#SBATCH --time=00:50:00
# TEST ONLY: the final demonstration in one run on the model MCU (docs/plans/2026-12-23-final-demo-order.md): the console
# hub -> [조사 모드] with [자동 탐사] -> [지도 만들기] -> [이 지도로 이동 모드] -> the wheels rolled a little -> the pallet put
# down -> tools/hwday/pallet_round.py: to it, forks in, up, to the drop place, down, back out, home. The hub, the bridge, the
# explorer, the build and the round run as on the truck; what is mocked: the world (mock_day/world.py, the truck's steering
# link, its frictions and its lift by time), the camera's reading (mock_day/demo_eye.py) and the presses
# (mock_day/person_demo.py). Wall-clock: no measurement job beside it. From a copy of the repository without .git.
#   [MOCK_ROOM=<json of boxes, a real room's>] [MOCK_PALLET_AT="4.19 -1.5 -25"] [MOCK_MARK_OFF="0 0 0"] [MOCK_DROP="7.25 -0.8 20"] [MOCK_HOME="0 0 0"]
#   [MOCK_STEER_DRIVE=5:0.5] (the board's image before 2026-12-23) sbatch -o <dir>/%j.log deploy/slurm/mock_demo.sbatch DIR
set -u
umask 0002
ROOT=$(pwd)
J=$(realpath -e "$1") && [ -d "$J" ] && [ "$J" != / ] || { echo "no folder $1"; exit 2; }
[ -z "$(find "$J" -mindepth 1 -print -quit)" ] || { echo "$J is not empty: one folder a day"; exit 2; }
[ -e "$ROOT/.git" ] && { echo "run it from a copy without .git"; exit 2; }
HERE=$ROOT/tests/integration/mock_day
export MOCK_DAY_PY=${VENV_PY:-/home/projects/forklift/.venv/bin/python}
export MOCK_DAY_BENCH=$J/world/bench.json HOME=$J/home XDG_RUNTIME_DIR=$J/x
export GRAPH_DUMP_CACHE=${GRAPH_DUMP_CACHE:-/home/projects/forklift/cache/slam_graph_dump}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MOCK_LIFT_PRESS=1 MOCK_KIND=bundled BENCH_LIDAR_VIEW=measured
unset XDG_CONFIG_HOME ${!TELEOP_@} ${!OPERATING_@} ${!CONSOLE_@}
PORT=${PORT:-$((20000 + 2 * (${SLURM_JOB_ID:-1} % 10000)))}
export FORKLIFT_STATE_DIR=$J/home/.local/state/forklift
# a room like the demonstration's when none is given: a zone of 13 x 7 m with the walls half a metre and more outside it
export MOCK_ROOM=${MOCK_ROOM:-"-3.7,10.7,-4.7,3.7;7.4,8.4,2.6,3.7;-3.7,-2.7,-4.7,-3.9;3.2,4.4,-4.7,-4.1;10.1,10.7,-2.0,-0.8"}
AT=${MOCK_PALLET_AT:-4.19 -1.5 -25} OFF=${MOCK_MARK_OFF:-0 0 0} DROP=${MOCK_DROP:-7.25 -0.8 20} HOMEP=${MOCK_HOME:-0 0 0}
read -r -a at <<< "$AT"; read -r -a drop <<< "$DROP"; read -r -a homep <<< "$HOMEP"
W=$J/world S=$XDG_RUNTIME_DIR/forklift
export MOCK_PALLET=50,50,0  # nowhere until it is put down
mkdir -p "$W" "$HOME/maps" "$HOME/.config"/forklift-{console,teleop} "$XDG_RUNTIME_DIR" "$J/log" "$HOME/hwday_looks"
: > "$J/steps.tsv"
run() { PYTHONPATH=$ROOT/src "$MOCK_DAY_PY" "$@"; }
pids=()
finish() {
  local p c m
  for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null; done
  for p in "${pids[@]}"; do wait "$p" 2>/dev/null; done
  for c in $(docker ps -q --no-trunc 2>/dev/null); do  # only a container with a mount in this job's folder or copy
    while IFS= read -r m; do
      case "$m" in "$J"|"$J"/*|"$ROOT"|"$ROOT"/*) echo "left container $c ($m)"; docker rm -f "$c"; break ;; esac
    done < <(docker inspect -f '{{range .Mounts}}{{.Source}}{{"\n"}}{{end}}' "$c" 2>/dev/null)
  done
}
trap finish EXIT
trap 'exit 143' TERM INT
FAILED=
step() {
  local name=$1 t0=$SECONDS code; shift
  [ -n "$FAILED" ] && { echo "=== $name left out: $FAILED failed"; return 1; }
  echo "=== $name $(date +%T)"
  "$@" > "$J/log/$name.log" 2>&1; code=$?
  printf '%s\t%s\t%s\n' "$name" "$code" "$((SECONDS - t0))" >> "$J/steps.tsv"
  echo "    exit $code, $((SECONDS - t0)) s"; tail -n 4 "$J/log/$name.log" | cut -c1-600
  [ "$code" -ne 0 ] && FAILED=$name
  return "$code"
}

ln -sfn "$ROOT" "$HOME/forklift"
cat > "$HOME/site_record.yaml" <<Y
kind: site_record/1
site: demo
date: "2026-12-23"
start_rear: [0.0, 0.0, 0.0]
marks:
  - {id: M1, xy: [1.0, 0.0], yaw_deg: 0.0}
  - {id: M2, xy: [2.0, 0.0], yaw_deg: 0.0}
  - {id: M3, xy: [3.0, 0.0], yaw_deg: 0.0}
zone: [${MOCK_ZONE:--3.0, 10.0, -4.0, 3.0}]
tape_tolerance_cm: 5.0
Y
cat > "$HOME/site_layout.yaml" <<Y
kind: site_layout/1
site: demo
pallets: []
drop_slots: []
fixed_objects: []
photos: []
Y

# the truck: its steering link and its motor's friction, the wheels' friction, the lift pressed by time
args=(); while IFS= read -r a; do args+=("$a"); done < <(run - <<'P'
import sys
sys.path[:0] = ["tests/integration", "tests/integration/mock_day"]
import truck_model_args as t
from forklift_core.plant import steer_link
from test_goto_drive_hil import STIFF
from test_pallet_round_hil import LIFT
for a in ("--steer-link", steer_link.load(use="loose").model_arg(), "--wheel-friction", t.WHEEL_FRICTION, "--wheel-together", "1", "--steer-friction", STIFF,
          *LIFT, "--kth-invalid-at-ms", "H:500"):
    print(f"--model-arg={a}")
P
)
[ "${#args[@]}" -ge 10 ] || { echo "no model arguments"; exit 1; }
[ -n "${MOCK_STEER_DRIVE:-}" ] && args+=(--model-arg=--steer-drive "--model-arg=$MOCK_STEER_DRIVE")
PYTHONPATH=$ROOT/src "$MOCK_DAY_PY" "$HERE/world.py" "$W" "$S" --build "$J/build" "${args[@]}" > "$J/log/world.log" 2>&1 & pids+=($!)
for _ in $(seq 180); do [ -s "$W/truth_now" ] && break; sleep 1; done
[ -s "$W/truth_now" ] || { echo "the world did not come up"; cat "$J/log/world.log"; exit 1; }
DEV=$(run -c 'import json,sys; print(json.load(open(sys.argv[1]))["pts"])' "$W/bench.json")
cat > "$HOME/.config/forklift-console/env" <<C
CONSOLE_PY=$HERE/truck_python.sh
CONSOLE_DEVICE=$DEV
CONSOLE_PORT=$PORT
CONSOLE_CHILD_PORT=$((PORT + 1))
CONSOLE_STATE_DIR=
CONSOLE_BUNDLE_ROOT=$HOME/maps
CONSOLE_SURVEY_SITE_RECORD=$HOME/site_record.yaml
CONSOLE_SURVEY_SOCKET=$S/scan_sdk.sock
CONSOLE_SITE_LAYOUT=$HOME/site_layout.yaml
C
cat > "$HOME/.config/forklift-teleop/env" <<C
TELEOP_PY=$HERE/truck_python.sh
TELEOP_DEVICE=$DEV
TELEOP_SCAN_SOCKET=$S/scan.sock
TELEOP_MIN_FREE_GB=2
TELEOP_EXTRA='--bench $W/bench.json'
C
cp deploy/jetson/teleop_console_run.sh "$HOME/.config/forklift-teleop/"
if ss -ltn | grep -q ":$PORT \|:$((PORT + 1)) "; then echo "port $PORT is taken"; exit 1; fi
bash deploy/jetson/console_run.sh > "$J/log/hub.log" 2>&1 & HUB=$!; pids+=("$HUB")
for _ in $(seq 90); do ss -ltn | grep -q ":$((PORT + 1)) " && break; sleep 1; done
kill -0 "$HUB" || { echo "the hub did not stay up"; cat "$J/log/hub.log"; exit 1; }
PYTHONPATH=$ROOT/src "$MOCK_DAY_PY" "$HERE/demo_eye.py" "$W" "$HOME/hwday_looks" > "$J/log/eye.log" 2>&1 & pids+=($!)

p() { local name=$1; shift; step "$name" run "$HERE/person_demo.py" "$name" "$PORT" "$W" "$@"; }
if [ -n "${PLAYWRIGHT_CORE:-}" ]; then  # the same presses on the console's own page, in a Chrome with no window (the laptop)
  step page env HOME="$J/chrome" node "$HERE/demo_page.mjs" "$PORT" "$W" demo
elif [ -n "${MOCK_PAGE:-}" ]; then  # the same from another machine through a tunnel: demo_page.mjs leaves page_done there
  echo "$PORT" > "$W/page_port"
  if [ "$MOCK_PAGE" = whole ]; then  # demo_whole.mjs: the pallet too is moved from the page; it is put down when put_now is left there
    (until [ -e "$W/put_now" ]; do sleep 1; done; run "$HERE/person_demo.py" put "$PORT" "$W" "${at[@]}" > "$J/log/put.log" 2>&1) & pids+=($!)
  fi
  step page timeout 2700 bash -c 'until [ -e "$0/page_done" ]; do sleep 1; done; exit "$(cat "$0/page_done")"' "$W"
else
  p survey_mode
  p survey
  p build
  p drive
  p roll
fi
if [ "${MOCK_PAGE:-}" != whole ]; then
sleep "${MOCK_PAUSE_S:-0}"  # the demonstration waits 30 s here: the pallet is put down
p put "${at[@]}"
MARK=$(run -c 'import sys; v = [float(x) for x in sys.argv[1:]]; print(*(f"{a + b:.2f}" for a, b in zip(v[:3], v[3:])))' ${at[@]} $OFF)
read -r -a mark <<< "$MARK"
round=(run tools/hwday/pallet_round.py)
ends=(--port "$PORT" --repo "$ROOT")
step round "${round[@]}" start --pallet "${mark[@]}" --drop "${drop[@]}" --home "${homep[@]}" "${ends[@]}"
for n in 1 2 3; do  # where it stopped the operator looks and goes on
  [ "$FAILED" = round ] || [ "$FAILED" = "next$((n - 1))" ] || break
  FAILED=; sleep 5; step "next$n" "${round[@]}" next "${ends[@]}"
done
fi
sleep 3
echo "=== steps"; cat "$J/steps.tsv"
finish; pids=()
run "$HERE/judge_demo.py" "$J" "${drop[@]}" "${homep[@]}"; code=$?
echo "judge exit $code${FAILED:+, $FAILED failed}"; du -sh "$J" | cut -f1
[ -n "$FAILED" ] && exit 1
exit "$code"
