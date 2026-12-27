#!/bin/bash
#SBATCH --job-name=mock_ops
#SBATCH --partition=compute
#SBATCH --cpus-per-task=8
#SBATCH --mem=6G
#SBATCH --time=00:25:00
# TEST ONLY: the 운용 half of the mock day alone (deploy/slurm/mock_day.sbatch, docs/plans/2026-12-17-mock-day-chain.md),
# on the map and the registration a mock day left in DIR: a new world, the hub, 운용 -> relocalize, load, drive, unload,
# return. Run from the same throw-away copy. Wall-clock: no measurement job beside it.
#   WN=<world's folder name> [MOCK_ARGS=...] [MOCK_PLAY_ENTRY=0.0585] [MOCK_UNTIL=<phase>] [MOCK_KIND=bundled] sbatch -o <log> mock_ops.sbatch DIR
# MOCK_PLAY_ENTRY writes the copy's vehicle.yaml entry over the one before; it stays there for the runs after it, so the
# runs without one come first.
# MOCK_KIND is read from DIR's registration (the pallet's size, day_kind.py); one given that differs is refused.
# After a failed step only the hub's end runs.
# MOCK_OPERATING_EXTRA: more real_autonomy.py arguments for the operating run (e.g. --cusp-presteer on).
# MOCK_TWO=1: two pallets placed on the console's map, one after the other, in one operating run (person_two.py,
# judge_two.py; --time=01:20:00). It writes DIR's placements; the next run on DIR sets them aside.
# MOCK_CAMERA=1 (with MOCK_TWO=1): each pallet is taken from one start by a made-up camera (operating_pty.camera), as on
# the truck; else the forks go in at the place on the map, the pocket check given up.
# MOCK_PAGE=1 (with MOCK_CAMERA=1): one pallet moved from the console's own page, from another machine through a tunnel (demo_whole.mjs with
# PAGE_BY=operating), its places marked there; the page's port in WN/page_port, its exit in WN/page_done.
# MOCK_ATTENDED=1: as mock_day.sbatch's. The lift is the truck's, by drive time with no encoder that reads;
# MOCK_LIFT="" has the encoder's, to compare.  MOCK_BUILD: the board model's own build folder (another tree on the same DIR).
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
export MOCK_DAY_BENCH=$J/${WN:?}/bench.json
export HOME=$J/home XDG_RUNTIME_DIR=$J/x
export GRAPH_DUMP_CACHE=${GRAPH_DUMP_CACHE:-/home/projects/forklift/cache/slam_graph_dump}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export BENCH_LIDAR_VIEW=${BENCH_LIDAR_VIEW-measured}  # the truck's beams; "": every beam answers up to 12 m
export MOCK_LIFT=${MOCK_LIFT-timed}
unset XDG_CONFIG_HOME
PORT=${PORT:-$((20000 + 2 * (${SLURM_JOB_ID:-1} % 10000)))}  # two ports a job
export FORKLIFT_STATE_DIR=$J/home/.local/state/forklift  # this truck's own recovery record: none yet, as on day 2
PP=$ROOT/src
run() { PYTHONPATH=$PP "$MOCK_DAY_PY" "$@"; }
unset ${!TELEOP_@} ${!OPERATING_@} ${!CONSOLE_@}  # the launch scripts read these: the day's own files alone give them
[ -e "$ROOT/.git" ] && { echo "run it from a copy without .git"; exit 2; }
alone
# another hub on these ports would be asked to operate (Codex 2026-12-18)
at_ports() { ss -ltnpH "( sport = :$PORT or sport = :$((PORT + 1)) )"; }
hub_ours() {  # the page's port is this day's hub, and whoever listens at either is it or its child
  local line p now
  now=$(at_ports) && grep -q ":$PORT " <<< "$now" || { echo "nobody listens at $PORT"; return 1; }
  while IFS= read -r line; do
    p=$(grep -o 'pid=[0-9]*' <<< "$line" | head -1 | cut -d= -f2)
    while [ "${p:-1}" -gt 1 ] && [ "$p" != "$HUB" ]; do p=$(ps -o ppid= -p "$p" | tr -d ' '); done
    [ "${p:-}" = "$HUB" ] || { echo "not this day's hub: $line"; return 1; }
  done <<< "$now"
}
asked() { hub_ours && run "$@"; }
[ -z "$(at_ports)" ] || { echo "the ports are taken: $(at_ports)"; exit 1; }
# the world and the judgement simulate the pallet the planner was registered with (2026-12-19, day_kind.py)
DAY_KIND=$(run "$HERE/day_kind.py" "$J/home/maps") || { echo "DIR has no registration to read the pallet from"; exit 2; }
[ -n "${MOCK_KIND+x}" ] && [ "$MOCK_KIND" != "$DAY_KIND" ] && {
  echo "MOCK_KIND=$MOCK_KIND, but DIR's pallet is registered as '${DAY_KIND:-default}'"; exit 2; }
export MOCK_KIND=$DAY_KIND
[ "${MOCK_CAMERA:-0}" = 1 ] && [ "$DAY_KIND" != bundled ] && {
  echo "MOCK_CAMERA=1 reads the bundled pallet, and DIR's is registered as '${DAY_KIND:-default}'"; exit 2; }
W=$J/$WN
mkdir -p "$W" "$HOME" "$XDG_RUNTIME_DIR"
mkdir -p "$J/log.$WN"; [ -L "$J/log" ] || mv "$J/log" "$J/log.first"; ln -sfn "log.$WN" "$J/log"; : > "$J/steps.tsv"; rm -rf "$J/home/.local/state/forklift"
# the pallets a run before put on this map go with that run's world: kept beside its log, not placed in this one's
[ -d "$J/home/maps/placements" ] && mv "$J/home/maps/placements" "$W/placements_before"
pids=()
finish() {
  for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null; done
  for p in "${pids[@]}"; do wait "$p" 2>/dev/null; done
  # containers live outside this job's cgroup. Only one with a mount that IS this job's folder or its copy of the
  # repository, or a path inside them (compared whole, never as a prefix): DIR and the copy are this job's alone
  local c m
  for c in $(docker ps -aq --no-trunc 2>/dev/null); do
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
  [ "$code" -ne 0 ] && FAILED=${FAILED:-$name}
  return "$code"
}

# --- the truck after day 1: its repository, its ~, its settings files
ln -sfn "$ROOT" "$HOME/forklift"
others() {  # the real bundles of this host: their files, sizes and times, before and after
  find "${OTHER_BUNDLES:-/home/projects/forklift/artifacts/slam_bundles}" -printf '%p %s %T@\n' 2>/dev/null | sort
}
export SLAM_BUNDLE_ROOT=$HOME/maps
mkdir -p "$SLAM_BUNDLE_ROOT" "$HOME/.config"/forklift-{console,teleop,operating,station}
echo 'lidar_device: /dev/serial/by-id/none' > "$HOME/.config/forklift-station/station.yaml"
for m in teleop operating; do cp deploy/jetson/${m}_console_run.sh "$HOME/.config/forklift-$m/"; done
# --- the world (the model MCU, the LiDAR), alive to the end
# its settings first: an entry a day before left may be of a form this code refuses
[ -z "${MOCK_PLAY_ENTRY:-}" ] || run "$HERE/truck_config.py" play || { echo "the play entry was not written"; exit 1; }
# the measured truck's link and friction unless told otherwise; MOCK_ARGS="" the exact model
MOCK_ARGS=${MOCK_ARGS-$(run "$HERE/truck_model_args.py")} || { echo "no model arguments"; exit 1; }
read -r -a margs <<< "$MOCK_ARGS"
# the operating run steers through the truck's table by default: off for a model without the link
case " $MOCK_ARGS " in *" --model-arg=--steer-link "*) LINK="" ;; *) LINK="--steer-link none" ;; esac
PYTHONPATH=$PP "$MOCK_DAY_PY" "$HERE/world.py" "$W" "$XDG_RUNTIME_DIR/forklift" --build "${MOCK_BUILD:-$J/build}" "${margs[@]}" \
  > "$J/log/world.log" 2>&1 & pids+=($!)
for _ in $(seq 180); do [ -s "$W/truth_now" ] && break; sleep 1; done
[ -s "$W/truth_now" ] || { echo "the world did not come up"; cat "$J/log/world.log"; exit 1; }
DEV=$(run -c 'import json,sys; print(json.load(open(sys.argv[1]))["pts"])' "$W/bench.json")
# without the model's own port a launch script would open its default: the real board's (Codex 2026-12-17)
case "$DEV" in /dev/pts/[0-9]*) ;; *) echo "no model port ($DEV)"; exit 1 ;; esac
S=$XDG_RUNTIME_DIR/forklift
common="SLAM_BUNDLE_ROOT=$SLAM_BUNDLE_ROOT"
cat > "$HOME/.config/forklift-console/env" <<C
CONSOLE_PY=$HERE/truck_python.sh
CONSOLE_DEVICE=$DEV
CONSOLE_PORT=$PORT
CONSOLE_CHILD_PORT=$((PORT + 1))
CONSOLE_STATE_DIR=
C
if [ "${MOCK_PAGE:-0}" != 0 ]; then  # the page marks places on the drive map: the one that is registered
  echo "CONSOLE_BUNDLE_ROOT=$SLAM_BUNDLE_ROOT" >> "$HOME/.config/forklift-console/env"
  run - "$SLAM_BUNDLE_ROOT" <<'P' || { echo "no drive map"; exit 1; }
import sys
from pathlib import Path
sys.path.insert(0, "tools")
import teleop_site_map
from forklift_core.live.site_pointer import read_pointer
from forklift_core.survey import drive_map_file as dmf
root = Path(sys.argv[1])
want = read_pointer(str(root))["map_id"]
builds = [dmf.judge_build(p.parent, int(p.stem.rsplit("b", 1)[1]), teleop_site_map.read_bundle) for p in root.glob("*/site_survey_b*.json")]
hit = [r for r in builds if r["map_id"] == want]
print([(r["map_id"], r["drivable"], r["refusals"]) for r in builds], want)
dmf.write_drive_map(hit[0], root / "drive_map.json")
P
fi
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
ONE=; grep -q -e "--one-mission" tools/real_autonomy.py && ONE=--one-mission
[ "${MOCK_TWO:-0}${MOCK_PAGE:-0}" != 00 ] && ONE=
[ "${MOCK_ATTENDED:-0}" = 0 ] || ONE="$ONE --attended lead-2026-12-22-attended"
cat > "$HOME/.config/forklift-operating/env" <<C
$common
OPERATING_EXTRA="$ONE $LINK ${MOCK_OPERATING_EXTRA:-}"
OPERATING_PY=$HERE/truck_python.sh
OPERATING_IMU=$([ "${MOCK_CAMERA:-0}" = 0 ] && echo none || echo d435i)
OPERATING_RECORD_RECOGNITION=off
C

for m in console teleop operating; do
  [ "$m" = teleop ] && teleop_env ""
  [ -s "$HOME/.config/forklift-$m/env" ] || { echo "$m's settings were not written"; exit 1; }
done
grep -q -- "^TELEOP_DEVICE=$DEV$" "$HOME/.config/forklift-teleop/env" && grep -q -- "^CONSOLE_DEVICE=$DEV$" "$HOME/.config/forklift-console/env" \
  && grep -q -- "--bench $W/bench.json" "$HOME/.config/forklift-teleop/env" || { echo "the settings do not name the model's port"; exit 1; }
[ "${MOCK_ATTENDED:-0}" = 0 ] && [ -n "${MOCK_PLAY_ENTRY:-}${MOCK_TWO_SPOTS:-}" ] && step config_s10 run "$HERE/truck_config.py" s10 "$SLAM_BUNDLE_ROOT"
bash deploy/jetson/console_run.sh > "$J/log/hub.log" 2>&1 & HUB=$!; pids+=("$HUB")
for _ in $(seq 90); do ss -ltn | grep -q ":$((PORT + 1)) " && break; sleep 1; done
kill -0 "$HUB" || { cat "$J/log/hub.log"; exit 1; }
hub_ours || exit 1
if [ "${MOCK_PAGE:-0}" != 0 ]; then
  echo "$PORT" > "$W/page_port"
  step page timeout 2700 bash -c 'until [ -e "$0/page_done" ]; do sleep 1; done; exit "$(cat "$0/page_done")"' "$W"
else
step hub_operating asked "$HERE/person.py" mode "$PORT" "$W" operating
if [ "${MOCK_TWO:-0}" != 0 ]; then step operate asked "$HERE/person_two.py" "$PORT" "$W"
else step operate asked "$HERE/person.py" operate "$PORT" "$W"; fi
fi
sleep 5
step hub_off2 asked "$HERE/person.py" mode "$PORT" "$W" off
echo "=== steps"; cat "$J/steps.tsv"
finish; pids=()  # the hub and the world end first: the truth is whole
[ "${MOCK_TWO:-0}" = 0 ] || run "$HERE/judge_two.py" "$W"
