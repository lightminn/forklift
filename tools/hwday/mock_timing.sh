#!/usr/bin/env bash
# The autonomy loop's timing with everything that runs beside it (docs/plans/2026-12-17-jetson-loop-timing.md): the mock
# day's operating half -- the hub, the operating run, slam_toolbox, the obstacle layer, the planner -- once, on the model
# MCU's pty. No real board is opened. Run on the Jetson by the job of jetson_compute_cost.sh, or anywhere to rehearse it.
#   bash tools/hwday/mock_timing.sh REPO DAY.tar OUT
# REPO is copied into OUT/mock/repo and only the copy is written (its config/real becomes the mock day's); everything runs
# from the copy. Results in OUT: loop_ticks.json, loop_ticks.txt, mock_timing.log. Exit 0: the mission completed and the
# ticks were summed; 3: the ticks were summed but the day did not complete (a result too); else no result. The day is ended
# after MOCK_TIMING_LIMIT_S, whatever of it still runs killed after MOCK_TIMING_GRACE_S more.
set -u
limit=${MOCK_TIMING_LIMIT_S:-1500} grace=${MOCK_TIMING_GRACE_S:-90}
repo=$(realpath -e "$1") && tar_=$(realpath -e "$2") && out=$(realpath -e "$3") || { echo "usage: mock_timing.sh REPO DAY.tar OUT"; exit 2; }
PY=${VENV_PY:-$repo/.venv/bin/python}
m=$out/mock
[ ! -e "$m" ] || { echo "$m is there already"; exit 2; }
case "$m/" in "$repo"/*) echo "OUT must be outside $repo"; exit 2 ;; esac
for c in docker cmake cc ss; do command -v "$c" > /dev/null || { echo "no $c here"; exit 2; }; done
# a link in the settings would be followed by the writes below, out of the copy (Codex 2026-12-18)
[ -z "$(find "$repo/config" -type l)" ] || { echo "a link in $repo/config"; exit 2; }
before=$(cd "$repo" && find config -type f -exec sha256sum {} + | sort)
mkdir -p "$m/repo" "$m/in" || exit 2
(cd "$repo" && tar --exclude=./.git --exclude=./.venv --exclude=./build --exclude=./data --exclude=./presentation -cf - .) \
  | tar -xf - -C "$m/repo" || { echo "the copy failed"; exit 2; }
tar -xf "$tar_" -C "$m/in" || { echo "$tar_ did not unpack"; exit 2; }
was=$(cat "$m/in/was") && [ -d "$m/in/config_real" ] && [ -d "$m/in/j/home/maps" ] || { echo "$tar_ is no mock day"; exit 2; }
[ -z "$(find "$m/in/config_real" -type l)" ] || { echo "a link in $tar_'s settings"; exit 2; }
if ! "$PY" -c 'import pytest' 2> /dev/null && [ -d "$m/in/pylib" ]; then
  # the day's helpers import the test modules; the Jetson's .venv has no pytest (jetson_setup.sh): the packed one, here only
  printf '#!/bin/sh\nPYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}%s"; export PYTHONPATH\nexec "%s" "$@"\n' "$m/in/pylib" "$PY" > "$m/python"
  chmod +x "$m/python" && PY=$m/python
fi
"$PY" -c 'import pytest, yaml, numpy, websockets' || { echo "the Python lacks a module the mock day needs"; exit 2; }
# the limits on the obstacle map's delay are the measured tree's, not the ones of when the day was packed (copy_day.sh
# marks them measured as it did then); the rest is the day's registered truck and site
rm -f "$m/in/config_real/obstacle_layer.yaml"
cp -rT "$m/in/config_real" "$m/repo/config/real" || exit 2
cd "$m/repo" || exit 2
# the two scripts below write config/real under their folder and remove containers that mount it: this copy, no other
[ "$(pwd -P)" = "$m/repo" ] && [ ! -e .git ] && [ "$(stat -c %i config/real/vehicle.yaml)" != "$(stat -c %i "$repo/config/real/vehicle.yaml")" ] \
  || { echo "not in the copy ($(pwd -P))"; exit 2; }
export VENV_PY="$PY"
left() {  # the processes of this day: its HOME is in their environment
  local p
  for p in /proc/[0-9]*; do
    [ "${p#/proc/}" != $$ ] && { tr '\0' '\n' < "$p/environ"; } 2> /dev/null | grep -qE "^HOME=$m/day/home$" && echo "${p#/proc/}"
  done
}
day() {
  bash tests/integration/mock_day/copy_day.sh "$m/in/j" "$m/day" "$was" || return
  WN=t1 MOCK_KIND="$(cat "$m/in/kind")" MOCK_PLAY_ENTRY=unmeasured:0.045 bash deploy/slurm/mock_ops.sbatch "$m/day" & local ops=$! k
  for ((k = 0; k < limit; k++)); do kill -0 "$ops" 2> /dev/null || break; sleep 1; done
  if kill -0 "$ops" 2> /dev/null; then
    echo "the day did not end in $limit s"; kill -TERM "$ops"
    for ((k = 0; k < grace; k++)); do kill -0 "$ops" 2> /dev/null || break; sleep 1; done
    kill -KILL "$ops" 2> /dev/null
  fi
  wait "$ops" 2> /dev/null
  k=$(left); [ -z "$k" ] || { echo "killed what was left:" $k; kill -KILL $k 2> /dev/null; }
  local c mount  # and the containers that mount this day or its copy, made but never started ones too
  for c in $(timeout 30 docker ps -aq --no-trunc 2> /dev/null); do
    while IFS= read -r mount; do
      case "$mount" in "$m"/*) echo "left container $c ($mount)"; timeout 60 docker rm -f "$c"; break ;; esac
    done < <(timeout 30 docker inspect -f '{{range .Mounts}}{{.Source}}{{"\n"}}{{end}}' "$c" 2> /dev/null)
  done
}
day > "$out/mock_timing.log" 2>&1
tail -n 12 "$out/mock_timing.log"
"$PY" tools/hwday/slam_start.py "$m/day/home/hwday/operating"
[ "$before" = "$(cd "$repo" && find config -type f -exec sha256sum {} + | sort)" ] || { echo "REPO CONFIG CHANGED"; exit 2; }
run=$(find "$m/day/home/hwday/operating" -name run.jsonl 2>/dev/null | sort | tail -1)
[ -n "$run" ] || { echo "no operating run was recorded"; exit 2; }
"$PY" tools/hwday/tick_intervals.py "$run" --json "$out/loop_ticks.json" > "$out/loop_ticks.txt" || exit 2
echo "note: heavier than the truck by the model MCU and the cast LiDAR, lighter by the camera, its recognition and the IMU" \
  >> "$out/loop_ticks.txt"
cat "$out/loop_ticks.txt"
awk -F'\t' '$1 == "operate" {seen = 1; if ($2 != 0) bad = 1} END {exit !(seen && !bad)}' "$m/day/steps.tsv" || { echo "the mission did not complete"; exit 3; }
