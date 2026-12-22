#!/usr/bin/env bash
# WARNING: jsync overwrites the Jetson's ~/forklift with this main tree -- if the Jetson holds hand edits not yet on main
# (real-truck values edited there), get them merged into main first, or they are lost.
# 2026-12-11 (plan docs/plans/2026-12-11-jetson-compute-cost.md): the Jetson's compute cost -- the insert-depth check's
# time and slam_toolbox's mapping cost per keyframe at correlation_search_space_dimension 0.5 and 0.8 on one recorded
# Isaac run -- against ws1 on the same input (tools/hwday/compute_cost_ws1_reference.json). A measurement only: it
# does not decide localization at 0.8 on the real truck (the plan's first section). Also the teleop scan permit's
# bundle install time at 3 / 18 / 34 / 65 arcs (tools/hwday/permit_install_bench.py; plan
# docs/plans/2026-12-11-teleop-permit-cycle.md 4): numbers for the lead's choice, no pass or fail.
# Last, the autonomy loop's tick intervals with SLAM, the obstacle layer and the planner beside it: the mock day's
# operating half on the model MCU (tools/hwday/mock_timing.sh; plan docs/plans/2026-12-17-jetson-loop-timing.md). The real
# board's port is never opened by it and no wheel is armed. A mission that does not complete there is a result too.
#   HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh prep   (laptop, ws1 reachable, any day before)
#   HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh run    (laptop, the Jetson on and the truck idle)
#   HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh mock   (as run, only its last step: the mock operating run)
#   HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh close  (as run, only the plan of a start 25 cm before the pallet)
#   HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh collect <stamp>   (the results of a run whose wait ended)
# prep copies the record from ws1 to $HW_OUT/cost_inputs/ with its sha256 list. run: from the main checkout at
# origin/main without tracked edits (tools/hwday/sync_main.sh first); the preflight (docker, the arm64 image's ID, the
# .venv's imports, two different CPUs both in the affinity) runs before anything is stopped. The measurement runs on the
# Jetson as its own transient user unit (forklift-ccost): it stops the console hub and starts it again when it ends,
# whatever happens to this laptop's ssh (Codex impl review 1 P1); the laptop waits on its status file, then copies the
# results back and reports the hub's state (never restarting it: LEAD_STEPS=7 is the operator's if it is not back). Not
# run: a teleop or bench console started by hand, the bench console unit active, the hub in a mode other than its
# start mode (a restart would change it -- review 1 P2), or a hub state that cannot be read. The A2M12 scan service
# keeps running (the truck's normal load; its state is recorded). Results to $HW_OUT/compute_cost_<stamp>/. Exit 0
# when every step ran, the copy back worked and both result files parse.
# COST_CPUS (default 4,5): the two Jetson CPUs -- slam_toolbox and its bridge on the first, the driver on the second.
# No sudo; ssh through jetson_lib.sh (sshpass -e).
set -u
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
# jetson_lib.sh sets -e and pipefail; every step here checks its own result (Codex impl review 2 P2: errexit turned the
# exit trap's inactive unit into a failure after DONE)
set +e +o pipefail
hw="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
UNIT=forklift-console
WS1_RUN=/home/projects/forklift/test_runs/slam_window_pr2/clean_line2_s39_w0.5/run
WS1_DAY=/home/projects/forklift/test_runs/mock_timing_day  # day.tar (tools/hwday/mock_timing_pack.sh)
FILES=(slam_records.json slam_log.npz day.tar)
IN="$HW_OUT/cost_inputs/clean_line2_s39"
CPUS="${COST_CPUS:-4,5}"
[[ "$CPUS" =~ ^([0-9]+),([0-9]+)$ && "${BASH_REMATCH[1]}" != "${BASH_REMATCH[2]}" ]] \
  || { echo "COST_CPUS must be two different CPU numbers like 4,5, got '$CPUS'"; exit 2; }
CCUNIT=forklift-ccost
WAIT_MIN="${COST_WAIT_MIN:-60}"
SOURCES=(tools/insert_depth_bench.py tools/slam_cost_table.py tools/slam_remap_drive.py tools/slam_cost_summary.py
         tools/slam_cost_container.sh deploy/slurm/slam_cost_replay.sbatch
         src/forklift_core/localization/insert_depth.py src/forklift_core/localization/near_numba.py
         src/forklift_core/localization/slam_link.py
         ros2/src/forklift_ros/forklift_ros/isaac_slam_bridge.py
         ros2/src/forklift_bringup/config/slam_toolbox_isaac_online.yaml
         tests/fixtures/insert_depth/b2a_s3_s40.npz tests/fixtures/insert_depth/b2a_s3_s40.reference.json
         tools/hwday/mock_timing.sh tools/hwday/tick_intervals.py tools/hwday/slam_start.py
         ros2/src/forklift_ros/forklift_ros/real_slam_bridge.py src/forklift_core/localization/lifecycle_drive.py
         tests/integration/mock_day/copy_day.sh
         tests/integration/mock_day/logins.py deploy/slurm/mock_ops.sbatch
         src/forklift_core/planning/plan_worker.py src/forklift_core/planning/pallet_mission.py
         tools/hwday/permit_install_bench.py tools/hwday/plan_time_bench.py tools/bridge_scan.py tools/teleop_bridge.py
         src/forklift_core/safety/teleop_drive.py src/forklift_core/control/drive_permission.py
         config/real/obstacle_layer_real.yaml config/real/vehicle.yaml)

case "${1:-}" in
  prep)
    mkdir -p "$IN"
    for f in "${FILES[@]}"; do
      from=$WS1_RUN; [[ "$f" == day.tar ]] && from=$WS1_DAY
      ssh -o ClearAllForwardings=yes ws1 "cat $from/$f" > "$IN/$f.part" && mv "$IN/$f.part" "$IN/$f" \
        || { echo "copy of $f from ws1 failed"; exit 1; }
      there="$(ssh -o ClearAllForwardings=yes ws1 "sha256sum $from/$f" | cut -d' ' -f1)"
      here="$(sha256sum "$IN/$f" | cut -d' ' -f1)"
      [[ "$here" == "$there" ]] || { echo "copy of $f differs from ws1"; exit 1; }
    done
    (cd "$IN" && sha256sum "${FILES[@]}" > SHA256SUMS)
    echo "prepared $IN"; cat "$IN/SHA256SUMS"; exit 0 ;;
  run|collect) STEPS=all ;;
  mock|close) STEPS=$1 ;;
  *) echo "usage: HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh prep|run|mock|close|collect <stamp>"; exit 2 ;;
esac

# the hub's state as one word -- manual, bench, active, inactive, failed -- or nothing when it cannot be read
hub_state() {
  jssh "hub=\$(systemctl --user show -p MainPID --value $UNIT 2>/dev/null); for p in \$(pgrep -u \"\$(id -u)\" -f 'tools/[t]eleop_bridge.py|tools/[b]ench_console.py'); do [ \"\$(ps -o ppid= -p \$p | tr -d ' ')\" = \"\$hub\" ] || { echo manual; exit 0; }; done; [ \"\$(systemctl --user is-active forklift-bench-console 2>/dev/null)\" = active ] && { echo bench; exit 0; }; systemctl --user is-active $UNIT" 2>/dev/null | tail -1
}
# the running hub's mode and start mode (GET /hub/status on its port), "mode default" or nothing
hub_mode() {
  jssh "PORT=\$(set -a; . \"\${XDG_CONFIG_HOME:-\$HOME/.config}/forklift-console/env\" >/dev/null 2>&1; echo \"\${CONSOLE_PORT:-8765}\"); ~/forklift/.venv/bin/python -c 'import json,sys,urllib.request; s=json.load(urllib.request.urlopen(\"http://127.0.0.1:%s/hub/status\" % sys.argv[1], timeout=5)); print(s[\"mode\"], s[\"default_mode\"], bool(s[\"switching\"]))' \$PORT" 2>/dev/null | tail -1
}
# the results of job $1 into $RUN: the copy must succeed, both JSON files parse and, if the hub was running, the job
# brought it back in its mode (Codex impl review 2 P1)
collect() {
  local stamp="$1" st rc
  st="$(jssh "cat ~/ccost/$stamp/status" 2>/dev/null)" || { echo "no status for $stamp on the Jetson" | tee -a "$log"; return 1; }
  echo "$st" | tee -a "$log"
  set -o pipefail
  if ! jssh "tar -C ~/ccost/$stamp --exclude=./mock -cf - ." | tar -xf - -C "$RUN"; then
    set +o pipefail; echo "COPY BACK of $stamp failed" | tee -a "$log"; return 1
  fi
  set +o pipefail
  for f in $(echo "$st" | grep -q '^steps ' || echo bench.json table.json); do
    /home/light/anaconda3/bin/python -c 'import json,sys; json.load(open(sys.argv[1]))' "$RUN/$f" 2>/dev/null \
      || { echo "RESULT $f missing or broken" | tee -a "$log"; return 1; }
  done
  [[ -s "$RUN/table.txt" ]] && tee -a "$log" < "$RUN/table.txt"
  [[ -s "$RUN/permit_install.txt" ]] && tee -a "$log" < "$RUN/permit_install.txt"
  # a run from before the step has none; a failed step is in JOB_EXIT (Codex r1 P3)
  echo "$st" | grep -q '^steps ' || /home/light/anaconda3/bin/python -c 'import json,sys; json.load(open(sys.argv[1]))' "$RUN/permit_install.json" 2>/dev/null \
    || echo "permit_install.json missing or broken (no teleop permit numbers)" | tee -a "$log"
  [[ -s "$RUN/plan_time.txt" ]] && tee -a "$log" < "$RUN/plan_time.txt"
  echo "$st" | grep -q '^steps mock$' || /home/light/anaconda3/bin/python -c 'import json,sys; json.load(open(sys.argv[1]))' "$RUN/plan_time.json" 2>/dev/null \
    || echo "plan_time.json missing or broken (no plan times)" | tee -a "$log"
  if echo "$st" | grep -q '^steps close$' && ! /home/light/anaconda3/bin/python -c 'import json,sys; rows = json.load(open(sys.argv[1]))["rows"]; sys.exit(not rows or not all(type(r.get("s")) in (int, float) and 0 <= r["s"] < 1e9 for r in rows))' "$RUN/plan_time.json" 2>/dev/null; then
    echo "plan_time.json missing or broken: nothing was measured (its text: $RUN/plan_time.txt)" | tee -a "$log"; return 1
  fi
  [[ -s "$RUN/mock_timing.txt" ]] && grep '^SLAM start' "$RUN/mock_timing.txt" | tee -a "$log"
  [[ -s "$RUN/loop_ticks.txt" ]] && tee -a "$log" < "$RUN/loop_ticks.txt"
  echo "$st" | grep -q '^steps close$' || /home/light/anaconda3/bin/python -c 'import json,sys; json.load(open(sys.argv[1]))' "$RUN/loop_ticks.json" 2>/dev/null \
    || { echo "loop_ticks.json missing or broken (no loop timing; $RUN/mock_timing.txt, mock_timing.log)" | tee -a "$log"; no_ticks=1; }
  if echo "$st" | grep -q '^hub_after ' && ! echo "$st" | grep -q '^hub_after ok'; then
    echo "THE HUB DID NOT COME BACK: $(echo "$st" | grep '^hub_after ')" | tee -a "$log"; return 1
  fi
  rc="$(echo "$st" | sed -n 's/^JOB_EXIT \([0-9]*\)$/\1/p' | tail -1)"
  [[ "$rc" == 0 ]] || { echo "the job ended ${rc:-without JOB_EXIT} (its log: $RUN/job.log)" | tee -a "$log"; return 1; }
  [[ -z "${no_ticks:-}" ]] || return 1  # the job wrote it and it did not come whole: collect again
}

if [[ "$1" == collect ]]; then
  [[ "${2:-}" =~ ^[0-9]{8}_[0-9]{6}$ ]] || { echo "collect needs the run's stamp (YYYYmmdd_HHMMSS)"; exit 2; }
  RUN="$HW_OUT/compute_cost_$2"; mkdir -p "$RUN"; log="$RUN/log.txt"
  collect "$2" && { echo "DONE results in $RUN (numbers to the lead)" | tee -a "$log"; exit 0; }
  echo "FAIL; log $log"; exit 1
fi

[[ -s "$IN/SHA256SUMS" ]] && (cd "$IN" && sha256sum -c --quiet SHA256SUMS) \
  || { echo "no checked inputs in $IN: run prep first"; exit 2; }
STAMP="$(date +%Y%m%d_%H%M%S)"
RUN="$HW_OUT/compute_cost_$STAMP"
mkdir -p "$RUN"
log="$RUN/log.txt"
git -C "$HW_REPO" fetch -q origin 2>/dev/null || echo "git fetch failed: comparing with the local origin/main"
head_rev="$(git -C "$HW_REPO" rev-parse --short HEAD)"
if [[ "$(git -C "$HW_REPO" rev-parse HEAD)" != "$(git -C "$HW_REPO" rev-parse origin/main)" ]] \
    || ! git -C "$HW_REPO" diff --quiet HEAD --; then
  echo "checkout $head_rev is not a clean origin/main (tools/hwday/sync_main.sh first)" | tee "$log"; exit 2
fi
want="${JETSON_HOSTNAME:-forklift-jetson}"
got="$(jssh hostname)"
[[ "$got" == "$want" ]] || { echo "$JHOST is '$got', not '$want'" | tee "$log"; exit 2; }
IMG="$(awk '$1 == "arm64" {print $2}' "$HW_REPO/deploy/ros2/scan_image_base.txt")"
IMG_ID="$(awk '$1 == "arm64" {print $3}' "$HW_REPO/deploy/ros2/scan_image_base.txt")"
echo "target $JHOST ($got), tree $head_rev, image $IMG, cpus $CPUS, results $RUN" | tee "$log"

state="$(hub_state || true)"
echo "console before: ${state:-unreadable}" | tee -a "$log"
case "$state" in
  active|inactive|failed) ;;
  manual|bench) echo "not run: a console started by hand or the bench console is running ($state)" | tee -a "$log"; exit 2 ;;
  *) echo "not run: the console hub's state could not be read" | tee -a "$log"; exit 2 ;;
esac
mode_before=
if [[ "$state" == active ]]; then
  mode_before="$(hub_mode || true)"
  read -r m d sw <<< "$mode_before"
  [[ -n "${m:-}" && "$m" == "${d:-}" && "${sw:-}" == False ]] \
    || { echo "not run: the hub is in mode '${m:-?}' (start mode '${d:-?}', switching ${sw:-?}); a restart would change it -- switch it back first" | tee -a "$log"; exit 2; }
fi
[[ "$(jssh "systemctl --user is-active $CCUNIT" 2>/dev/null | tail -1)" != active ]] \
  || { echo "not run: $CCUNIT is already running on the Jetson" | tee -a "$log"; exit 2; }

jsync 2>&1 | tee -a "$log"
[[ "${PIPESTATUS[0]}" == 0 ]] || { echo "not run: jsync failed (above); nothing was stopped" | tee -a "$log"; exit 2; }
for f in "${SOURCES[@]}"; do
  here="$(git -C "$HW_REPO" show "HEAD:$f" | sha256sum | cut -d' ' -f1)"
  there="$(jssh "sha256sum ~/forklift/$f" | cut -d' ' -f1)"
  [[ "$here" == "$there" ]] || { echo "SOURCE DIFFERS $f (Jetson ${there:-missing})" | tee -a "$log"; exit 2; }
done
echo "sources match $head_rev" | tee -a "$log"
# the inputs, checked again on the Jetson after the copy
jssh "mkdir -p ~/ccost/in" || exit 2
for f in "${FILES[@]}" SHA256SUMS; do
  jssh "cat > ~/ccost/in/$f" < "$IN/$f" || { echo "copy of $f to the Jetson failed" | tee -a "$log"; exit 2; }
done
# preflight, before anything is stopped (Codex plan review 1 P3)
jssh "IMG='$IMG' IMG_ID='$IMG_ID' CPUS='$CPUS' bash -s" <<'REMOTE' 2>&1 | tee -a "$log"
cd ~/forklift || exit 1
fail=0
(cd ~/ccost/in && sha256sum -c --quiet SHA256SUMS) || { echo "PREFLIGHT inputs differ after the copy"; fail=1; }
docker info >/dev/null 2>&1 || { echo "PREFLIGHT docker does not answer"; fail=1; }
id="$(docker image inspect -f '{{.Id}}' "$IMG" 2>/dev/null)"
[ "$id" = "$IMG_ID" ] || { echo "PREFLIGHT image $IMG is '${id:-missing}', not $IMG_ID"; fail=1; }
PYTHONPATH=src .venv/bin/python -c 'import numpy, forklift_core.localization.insert_depth, forklift_core.live.spool' \
  || { echo "PREFLIGHT the .venv does not import the tools' modules"; fail=1; }
online="$(cat /sys/devices/system/cpu/online)"
for c in ${CPUS//,/ }; do [ -e /sys/devices/system/cpu/cpu$c ] && [ "$(cat /sys/devices/system/cpu/cpu$c/online 2>/dev/null || echo 1)" = 1 ] \
  || { echo "PREFLIGHT cpu $c is not online ($online)"; fail=1; }; done
# both CPUs in the affinity taskset gives (a repeated or offline one is dropped silently -- Codex impl review 1 P2)
aff="$(taskset -c "$CPUS" sh -c 'grep Cpus_allowed_list /proc/self/status' 2>/dev/null | awk '{print $2}')"
# the kernel writes ranges (4-5): expanded before the look-up (Codex impl review 2 P2)
expanded=","
for part in ${aff//,/ }; do
  case "$part" in *-*) for ((x = ${part%-*}; x <= ${part#*-}; x++)); do expanded="$expanded$x,"; done ;;
                  *) expanded="$expanded$part," ;; esac
done
for c in ${CPUS//,/ }; do case "$expanded" in *",$c,"*) ;; *) echo "PREFLIGHT cpu $c is not in the affinity '$aff'"; fail=1 ;; esac; done
echo "PREFLIGHT_EXIT $fail"
REMOTE
[[ "$(sed -n 's/^PREFLIGHT_EXIT \([0-9]*\)$/\1/p' "$log" | tail -1)" == 0 ]] \
  || { echo "not run: the preflight failed (above); nothing was stopped" | tee -a "$log"; exit 2; }

# the job, run on the Jetson in its own unit: it stops the hub and starts it again on every exit
jssh "mkdir -p ~/ccost/$STAMP && cat > ~/ccost/$STAMP/job.sh" <<'JOB' || { echo "not run: the job could not be written" | tee -a "$log"; exit 2; }
set -u
cd ~/forklift || exit 1
O=~/ccost/$STAMP
ST=$O/status
RC=1
PORT=$(set -a; . "${XDG_CONFIG_HOME:-$HOME/.config}/forklift-console/env" >/dev/null 2>&1; echo "${CONSOLE_PORT:-8765}")
# "mode switching listening" from the hub's own status, or nothing
hub_now() {
  .venv/bin/python -c 'import json,sys,urllib.request; s=json.load(urllib.request.urlopen("http://127.0.0.1:%s/hub/status" % sys.argv[1], timeout=5)); c=s.get("child") or {}; print(s["mode"], bool(s["switching"]), bool(c.get("listening")))' "$PORT" 2>/dev/null
}
restore() {
  if [ "$HUB_WAS" = active ]; then
    systemctl --user reset-failed forklift-console 2>/dev/null
    systemctl --user start forklift-console
    # back means the hub answers in its earlier mode with its backend listening, within 90 s (Codex impl review 2 P1)
    back=
    for i in $(seq 90); do
      [ "$(hub_now)" = "$HUB_MODE False True" ] && { back=ok; break; }
      sleep 1
    done
    if [ "$back" = ok ]; then echo "hub_after ok $HUB_MODE" >> "$ST"
    else echo "hub_after failed: unit $(systemctl --user is-active forklift-console), status '$(hub_now)'" >> "$ST"
      [ "$RC" = 0 ] && RC=4
    fi
  fi
  echo "JOB_EXIT $RC" >> "$ST"
}
trap restore EXIT
trap 'exit 143' TERM INT HUP
echo "started $(date -Is) hub $HUB_WAS" > "$ST"
now="$(systemctl --user is-active forklift-console)"
case "$HUB_WAS:$now" in
  active:active|inactive:inactive|inactive:failed|failed:failed|failed:inactive) ;;
  *) echo "hub changed since the check ($HUB_WAS -> $now)" >> "$ST"; HUB_WAS=none; exit 3 ;;
esac
if [ "$HUB_WAS" = active ]; then
  # the mode again just before the stop: the operator may have switched it since the laptop's look (review 2 P2)
  m="$(hub_now)"
  [ "$m" = "$HUB_MODE False True" ] || { echo "hub mode changed since the check ('$m', expected '$HUB_MODE False True')" >> "$ST"; HUB_WAS=none; exit 3; }
  systemctl --user stop forklift-console
  now="$(systemctl --user is-active forklift-console)"
  [ "$now" = inactive ] || [ "$now" = failed ] || { echo "hub still $now" >> "$ST"; exit 3; }
fi
rc=0
envrec() {
  { echo "== $1 $(date -Is)"; nvpmodel -q 2>&1 | head -3
    for z in /sys/class/thermal/thermal_zone*; do echo "temp $(cat $z/type) $(cat $z/temp)"; done
    for c in /sys/devices/system/cpu/cpu[0-9]*; do echo "freq $(basename $c) $(cat $c/cpufreq/scaling_cur_freq 2>/dev/null)"; done
    echo "load $(cat /proc/loadavg)"; echo "scan_service $(systemctl --user is-active forklift-scan 2>/dev/null)"
  } >> "$O/env.txt"
}
[ "${STEPS:-all}" = all ] || echo "steps $STEPS" >> "$ST"
if [ "${STEPS:-all}" = all ]; then
envrec bench_before
echo "step bench" >> "$ST"
PYTHONPATH=src .venv/bin/python tools/insert_depth_bench.py tests/fixtures/insert_depth/b2a_s3_s40.npz --draws 5 \
  --json "$O/bench.json" || { echo "STEP_FAIL bench" >> "$ST"; rc=1; }
envrec bench_after
echo "step permit_install" >> "$ST"
PYTHONPATH=src .venv/bin/python tools/hwday/permit_install_bench.py --json "$O/permit_install.json" \
  > "$O/permit_install.txt" 2>&1 || { echo "STEP_FAIL permit_install" >> "$ST"; rc=1; }
envrec permit_install_after
echo "step plan_time" >> "$ST"  # the real run's mission plan, an easy place and one at the zone's edge (2026-12-17)
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python tools/hwday/plan_time_bench.py --json "$O/plan_time.json" \
  > "$O/plan_time.txt" 2>&1 || { echo "STEP_FAIL plan_time" >> "$ST"; rc=1; }
envrec plan_time_after
k=0
for w in 0.5 0.8 0.8 0.5; do
  k=$((k+1)); sets=; [ $w = 0.8 ] && sets=correlation_search_space_dimension=0.8
  envrec "r${k}_w${w}_before"
  echo "step replay r${k}_w$w" >> "$ST"
  SPARSE_MIN_RETURNS=150 SLAM_IMAGE="$IMG" VENV_PY="$PWD/.venv/bin/python" taskset -c "$CPUS" \
    bash deploy/slurm/slam_cost_replay.sbatch "$O/r${k}_w$w" ~/ccost/in "$sets" --noise-seed 39 \
    > "$O/r${k}_w$w.log" 2>&1 || { echo "STEP_FAIL replay r${k}_w$w" >> "$ST"; rc=1; }
  envrec "r${k}_w${w}_after"
done
PYTHONPATH=src .venv/bin/python tools/slam_cost_table.py "$O"/r1_w0.5 "$O"/r2_w0.8 "$O"/r3_w0.8 "$O"/r4_w0.5 \
  --inputs ~/ccost/in --reference tools/hwday/compute_cost_ws1_reference.json --json "$O/table.json" \
  > "$O/table.txt" 2>&1 || { echo "STEP_FAIL table" >> "$ST"; rc=1; }
fi
if [ "${STEPS:-all}" = close ]; then
envrec plan_close_before
echo "step plan_close" >> "$ST"
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python tools/hwday/plan_time_bench.py --places close \
  --json "$O/plan_time.json" > "$O/plan_time.txt" 2>&1 || { echo "STEP_FAIL plan_close" >> "$ST"; rc=1; }
envrec plan_close_after
RC=$rc
exit $rc
fi
envrec mock_ops_before
echo "step mock_ops" >> "$ST"  # the last: whatever it does, the results above are there
bash tools/hwday/mock_timing.sh "$PWD" ~/ccost/in/day.tar "$O" > "$O/mock_timing.txt" 2>&1
case $? in
  0) ;;
  3) echo "mock_ops: the mission did not complete (its ticks are a result)" >> "$ST" ;;
  *) echo "STEP_FAIL mock_ops" >> "$ST"; rc=1 ;;
esac
envrec mock_ops_after
RC=$rc
JOB
read -r hub_m _ <<< "$mode_before"
if ! jssh "systemd-run --user --unit=$CCUNIT --collect --quiet --setenv=STAMP=$STAMP --setenv=HUB_WAS=$state --setenv=HUB_MODE=${hub_m:-none} --setenv=IMG=$IMG --setenv=CPUS=$CPUS --setenv=STEPS=$STEPS bash -c 'bash ~/ccost/$STAMP/job.sh > ~/ccost/$STAMP/job.log 2>&1'" >> "$log" 2>&1; then
  # the request may have reached the Jetson before the link dropped (Codex impl review 3 P2): look before saying
  sleep 5
  if jssh "test -s ~/ccost/$STAMP/status || systemctl --user is-active --quiet $CCUNIT" 2>/dev/null; then
    echo "the start was not confirmed but job $STAMP is there; follow it with: HW_DAY=$HW_DAY bash tools/hwday/jetson_compute_cost.sh collect $STAMP" | tee -a "$log"
  else
    echo "the job's start could not be confirmed (no status, no unit seen); if the link is down, check later with: ... collect $STAMP" | tee -a "$log"
  fi
  exit 2
fi
echo "job $STAMP started on the Jetson as $CCUNIT; waiting up to $WAIT_MIN min (an ssh drop does not stop it)" | tee -a "$log"

# after the wait: the hub's state reported only -- the job alone restarts a hub it stopped (Codex impl review 3 P2: the
# laptop restarting it overturned the job's refusal to stop a hub switched since the look)
check_hub() {
  local rc=$? running
  running="$(jssh "systemctl --user is-active $CCUNIT" 2>/dev/null | tail -1)"  # inactive answers non-zero
  case "$running" in
    active|activating|deactivating)
      echo "the job still runs on the Jetson; it starts the hub itself when it ends. Later: ... collect $STAMP" | tee -a "$log" ;;
    *)
      echo "console after: unit $(jssh "systemctl --user is-active $UNIT" 2>/dev/null | tail -1), status '$(hub_mode)' (before: $state '$mode_before')" | tee -a "$log"
      [[ "$state" != active || "$(hub_mode)" == "$mode_before" ]] \
        || echo "THE HUB IS NOT AS BEFORE: look at the job's status line; to start it: HW_DAY=$HW_DAY LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh" | tee -a "$log" ;;
  esac
  exit "$rc"
}
trap check_hub EXIT
seen=
for ((i = 0; i < WAIT_MIN * 4; i++)); do
  st="$(jssh "cat ~/ccost/$STAMP/status" 2>/dev/null)" || { sleep 15; continue; }
  last="$(echo "$st" | tail -1)"; [[ "$last" != "$seen" ]] && { echo "  $last"; seen="$last"; }
  echo "$st" | grep -q '^JOB_EXIT ' && break
  sleep 15
done
echo "$st" | grep -q '^JOB_EXIT ' || { echo "WAIT ENDED before the job did; later: HW_DAY=$HW_DAY bash tools/hwday/jetson_compute_cost.sh collect $STAMP" | tee -a "$log"; exit 1; }
if collect "$STAMP"; then
  echo "DONE tree $head_rev; results in $RUN (numbers to the lead)" | tee -a "$log"; exit 0
fi
echo "FAIL; log $log" | tee -a "$log"
exit 1
