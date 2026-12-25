#!/bin/bash
#SBATCH --job-name=mock_day
#SBATCH --partition=compute
#SBATCH --cpus-per-task=8
#SBATCH --mem=6G
#SBATCH --time=00:50:00
# TEST ONLY: the truck's whole day in one run on the model MCU (docs/plans/2026-12-17-mock-day-chain.md): the console hub
# -> the survey by hand and [자동 탐사] -> the map build and registration -> the hub's 운용 mode -> relocalize, load,
# drive, unload, return -> complete. Run from a throw-away copy of the repository (no .git: its config/real is
# rewritten). The launch scripts of deploy/jetson, the build and the registration run as on the truck; what differs is
# in the plan's table. Wall-clock: no measurement job beside it.
#   [MOCK_ARGS=""] [MOCK_PLAY_ENTRY=0.0585] [MOCK_PALLET=3.0,0.05,0] sbatch -o <dir>/%j.log deploy/slurm/mock_day.sbatch DIR
# MOCK_NO_MARKS=1: the survey's drive without a press of M1-M3 (2026-12-24, the truck's). MOCK_ATTENDED=1: the committed
# config/real and S10 record as they are, the operating run --attended without a stop check. MOCK_ROOM (world.py) with
# MOCK_ZONE=x0,x1,y0,y1. MOCK_END=register: the day ends with the registration (mock_ops.sbatch goes on from it).
# DIR (short: a socket path under it must fit 107 bytes) gets home/ (the truck's ~), steps.tsv (step, exit, seconds),
# the world's truth and every log. After a failed step only the hub's end and the judge run.
set -u
umask 0002  # the Jetson's: a folder made without a mode is group-writable there (slam_launch:runtime_dir, 2026-12-22)
ROOT=$(pwd)
J=$(realpath -e "$1") && [ -d "$J" ] && [ "$J" != / ] || { echo "no folder $1"; exit 2; }
alone() {  # a second run here would take away the first one's containers and world (2026-12-25): refused while it is up
  exec 8>> "$J/.run.lock" 9>> "$ROOT/.run.lock"
  flock -n 8 && flock -n 9 || { echo "another run is up in $J or on its copy $ROOT"; exit 2; }
}
HERE=$ROOT/tests/integration/mock_day
export MOCK_DAY_PY=${VENV_PY:-/home/projects/forklift/.venv/bin/python}
export MOCK_DAY_BENCH=$J/world/bench.json
export HOME=$J/home XDG_RUNTIME_DIR=$J/x
export GRAPH_DUMP_CACHE=${GRAPH_DUMP_CACHE:-/home/projects/forklift/cache/slam_graph_dump}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export BENCH_LIDAR_VIEW=${BENCH_LIDAR_VIEW-measured}  # the truck's beams; "": every beam answers up to 12 m
unset XDG_CONFIG_HOME
PORT=${PORT:-$((20000 + 2 * (${SLURM_JOB_ID:-1} % 10000)))}  # two ports a job
export FORKLIFT_STATE_DIR=$J/home/.local/state/forklift  # this truck's own recovery record: none yet, as on day 2
PP=$ROOT/src
run() { PYTHONPATH=$PP "$MOCK_DAY_PY" "$@"; }
[ -z "$(find "$J" -mindepth 1 -print -quit)" ] || { echo "$J is not empty: one folder a day"; exit 2; }
unset ${!TELEOP_@} ${!OPERATING_@} ${!CONSOLE_@}  # the launch scripts read these: the day's own files alone give them
[ -e "$ROOT/.git" ] && { echo "run it from a copy without .git"; exit 2; }
alone
W=$J/world
mkdir -p "$W" "$HOME" "$XDG_RUNTIME_DIR" "$J/log"
: > "$J/steps.tsv"
pids=()
finish() {
  for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null; done
  for p in "${pids[@]}"; do wait "$p" 2>/dev/null; done
  # containers live outside this job's cgroup. Only one with a mount that IS this job's folder or its copy of the
  # repository, or a path inside them (compared whole, never as a prefix): DIR and the copy are this job's alone
  local c m
  for c in $(docker ps -q --no-trunc 2>/dev/null); do
    while IFS= read -r m; do
      case "$m" in "$J"|"$J"/*|"$ROOT"|"$ROOT"/*) echo "left container $c ($m)"; docker rm -f "$c"; break ;; esac
    done < <(docker inspect -f '{{range .Mounts}}{{.Source}}{{"\n"}}{{end}}' "$c" 2>/dev/null)
  done
}
trap finish EXIT
trap 'exit 143' TERM INT
FAILED=
step() {  # step NAME COMMAND...: its exit and time kept; after a failed one the rest are left out, but for the hub's end
  local name=$1 t0=$SECONDS code; shift
  [ -n "$FAILED" ] && [ "$name" != hub_off2 ] && { echo "=== $name left out: $FAILED failed"; return 1; }
  echo "=== $name $(date +%T)"
  "$@" > "$J/log/$name.log" 2>&1; code=$?
  printf '%s\t%s\t%s\n' "$name" "$code" "$((SECONDS - t0))" >> "$J/steps.tsv"
  echo "    exit $code, $((SECONDS - t0)) s"; tail -n 3 "$J/log/$name.log" | cut -c1-600
  [ "$name" = build ] && case "$code" in 1|5) return "$code" ;; esac  # warnings only: the registration decides
  [ "$code" -ne 0 ] && FAILED=${FAILED:-$name}
  return "$code"
}

# --- the truck after day 1: its repository, its ~, its settings files
ln -sfn "$ROOT" "$HOME/forklift"
others() {  # the real bundles of this host: their files, sizes and times, before and after
  find "${OTHER_BUNDLES:-/home/projects/forklift/artifacts/slam_bundles}" -printf '%p %s %T@\n' 2>/dev/null | sort
}
others > "$J/bundles.before"
DAY1=day1; [ "${MOCK_ATTENDED:-0}" = 0 ] || DAY1=lidar  # the frames' own facts alone
step config_day1 run "$HERE/truck_config.py" "$DAY1" || exit 1
export SLAM_BUNDLE_ROOT=$HOME/maps
mkdir -p "$SLAM_BUNDLE_ROOT" "$HOME/.config"/forklift-{console,teleop,operating,station}
echo 'lidar_device: /dev/serial/by-id/none' > "$HOME/.config/forklift-station/station.yaml"
for m in teleop operating; do cp deploy/jetson/${m}_console_run.sh "$HOME/.config/forklift-$m/"; done
sed "s/^site: FILL/site: mock/; s/^date: \"FILL\"/date: \"2026-12-17\"/" \
  config/real/site/line_site_record_explore.template.yaml > "$HOME/site_record.yaml"
[ -z "${MOCK_ZONE:-}" ] || sed -i "s/^zone: .*/zone: [${MOCK_ZONE//,/, }]/" "$HOME/site_record.yaml"
export MOCK_PALLET=${MOCK_PALLET:-3.6,0.0,0.0}  # x, y (m), yaw (deg): where the pallet really is and is registered
IFS=, read -r PX PY PYAW <<< "$MOCK_PALLET"
export MOCK_KIND=${MOCK_KIND:-}  # bundled: the truck's own pallet by its 45.5 cm face (world.py), registered with its size
SIZE="depth_m: 0.6, width_m: 0.8"; [ "$MOCK_KIND" = bundled ] && SIZE="depth_m: 0.295, width_m: 0.455"
cat > "$HOME/site_layout.yaml" <<Y
kind: site_layout/1
site: mock
pallets:
  - {id: P1, type: s10_pallet, xy: [$PX, $PY], yaw_deg: $PYAW, $SIZE, surface_m: 0.0}
drop_slots:
  - {id: D1, xy: [4.0, -1.5], yaw_deg: -90.0, surface_m: 0.0}
fixed_objects: []
photos: []
Y

# --- the world (the model MCU, the LiDAR), alive to the end
# the measured truck's link and friction unless told otherwise; MOCK_ARGS="" the exact model
MOCK_ARGS=${MOCK_ARGS-$(run "$HERE/truck_model_args.py")} || { echo "no model arguments"; exit 1; }
read -r -a margs <<< "$MOCK_ARGS"
# the operating run steers through the truck's table by default: off for a model without the link
case " $MOCK_ARGS " in *" --model-arg=--steer-link "*) LINK="" ;; *) LINK="--steer-link none" ;; esac
PYTHONPATH=$PP "$MOCK_DAY_PY" "$HERE/world.py" "$W" "$XDG_RUNTIME_DIR/forklift" --build "$J/build" "${margs[@]}" \
  > "$J/log/world.log" 2>&1 & pids+=($!)
for _ in $(seq 180); do [ -s "$W/truth_now" ] && break; sleep 1; done
[ -s "$W/truth_now" ] || { echo "the world did not come up"; cat "$J/log/world.log"; exit 1; }
DEV=$(run -c 'import json,sys; print(json.load(open(sys.argv[1]))["pts"])' "$W/bench.json")
S=$XDG_RUNTIME_DIR/forklift
common="SLAM_BUNDLE_ROOT=$SLAM_BUNDLE_ROOT"
cat > "$HOME/.config/forklift-console/env" <<C
CONSOLE_PY=$HERE/truck_python.sh
CONSOLE_DEVICE=$DEV
CONSOLE_PORT=$PORT
CONSOLE_CHILD_PORT=$((PORT + 1))
CONSOLE_STATE_DIR=
C
teleop_env() {
  cat > "$HOME/.config/forklift-teleop/env" <<C
$common
TELEOP_PY=$HERE/truck_python.sh
TELEOP_DEVICE=$DEV
TELEOP_MIN_FREE_GB=2
TELEOP_EXTRA='--bench $W/bench.json $1'
C
}
# one transport ends the day's run: past #964 an operating run waits for the next mission unless told so
ATTENDED=; [ "${MOCK_ATTENDED:-0}" = 0 ] || ATTENDED="--attended lead-2026-12-22-attended"
ONE=; grep -q -e "--one-mission" tools/real_autonomy.py && ONE=--one-mission
cat > "$HOME/.config/forklift-operating/env" <<C
$common
OPERATING_EXTRA="$ONE $LINK $ATTENDED"
OPERATING_PY=$HERE/truck_python.sh
OPERATING_IMU=none
OPERATING_RECORD_RECOGNITION=off
C

# --- 1, 2: the hub, the survey with [자동 탐사]
teleop_env "--survey m --site-record $HOME/site_record.yaml --survey-socket $S/scan_sdk.sock --survey-explore"
if ss -ltn | grep -q ":$PORT \|:$((PORT + 1)) "; then echo "port $PORT is taken"; exit 1; fi
bash deploy/jetson/console_run.sh > "$J/log/hub.log" 2>&1 & HUB=$!; pids+=("$HUB")
for _ in $(seq 90); do grep -q '{"survey": ' "$J/log/hub.log" && ss -ltn | grep -q ":$((PORT + 1)) " && break; sleep 1; done
kill -0 "$HUB" || { echo "the hub did not stay up"; cat "$J/log/hub.log"; exit 1; }
# the field sheet's explorer but for its path: 30 m, not the truck's 80, for the job's time limit
(
  PYTHONPATH=$PP "$MOCK_DAY_PY" tools/live_console_probe.py --port "$PORT" --scenario explore --explore-handoff \
    --explore-inset-per-m 0.05 --explore-inset-max-m 0.6 --explore-path-m 30 --report "$W/explore.json" \
    > "$J/log/explorer.log" 2>&1
  echo $? > "$W/explorer.exit"
) & pids+=($!)
sleep 5
step survey run "$HERE/person.py" survey "$PORT" "$W"
step hub_off run "$HERE/person.py" mode "$PORT" "$W" off

# --- 3: the map, the registration
SURVEY=$SLAM_BUNDLE_ROOT/$(cat "$W/survey_folder" 2>/dev/null || echo m_s1)
step build env VENV_PY="$MOCK_DAY_PY" PYTHONPATH=$PP nice -n 10 "$MOCK_DAY_PY" tools/real_survey_build.py all "$SURVEY" \
  --site-layout "$HOME/site_layout.yaml"
BUILD_N=$(grep '^{' "$J/log/build.log" | tail -n 1 | run -c 'import json,sys; print((json.loads(sys.stdin.read() or "{}").get("build") or "b1").rsplit("b", 1)[1])')
step register run "$HERE/register_mock.py" "$SURVEY" --build "$BUILD_N" --site-layout "$HOME/site_layout.yaml" \
  --registry "$SLAM_BUNDLE_ROOT/site_registry.yaml" --vehicle config/real/vehicle.yaml --lidar config/real/lidar.yaml
if [ "${MOCK_ATTENDED:-0}" = 0 ]; then step config_s10 run "$HERE/truck_config.py" s10 "$SLAM_BUNDLE_ROOT"
else step config_s10 true; fi  # the record as committed
if [ "${MOCK_END:-}" = register ]; then
  step hub_off2 run "$HERE/person.py" mode "$PORT" "$W" off
  echo "=== steps"; cat "$J/steps.tsv"
  [ -z "$FAILED" ]; exit
fi

# --- 4-6: back to teleop without the survey, then 운용
teleop_env ""
step hub_teleop run "$HERE/person.py" mode "$PORT" "$W" teleop
step look run "$HERE/person.py" look "$PORT" "$W"
step hub_operating run "$HERE/person.py" mode "$PORT" "$W" operating
step operate run "$HERE/person.py" operate "$PORT" "$W"
sleep 5
step hub_off2 run "$HERE/person.py" mode "$PORT" "$W" off
echo "=== steps"; cat "$J/steps.tsv"
finish; pids=()  # the hub and the world end first: the truth is whole
others > "$J/bundles.after"
run "$HERE/judge.py" "$J" > "$J/log/judge.log" 2>&1; code=$?
echo "judge exit $code${FAILED:+, $FAILED failed}"; du -sh "$J" | cut -f1
[ -n "$FAILED" ] && exit 1
exit "$code"
