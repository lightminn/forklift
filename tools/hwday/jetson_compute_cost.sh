#!/usr/bin/env bash
# WARNING: jsync overwrites the Jetson's ~/forklift with this main tree -- if the Jetson holds hand edits not yet on main
# (real-truck values edited there), get them merged into main first, or they are lost.
# 2026-12-11 (plan docs/plans/2026-12-11-jetson-compute-cost.md): the Jetson's compute cost -- the insert-depth check's
# time and slam_toolbox's mapping cost per keyframe at correlation_search_space_dimension 0.5 and 0.8 on one recorded
# Isaac run -- against ws1 on the same input (tools/hwday/compute_cost_ws1_reference.json). A measurement only: it
# does not decide localization at 0.8 on the real truck (the plan's first section).
#   HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh prep   (laptop, ws1 reachable, any day before)
#   HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh run    (laptop, the Jetson on and the truck idle)
# prep copies the record from ws1 to $HW_OUT/cost_inputs/ with its sha256 list. run: from the main checkout at
# origin/main without tracked edits (tools/hwday/sync_main.sh first); the preflight (docker, the arm64 image's ID, the
# .venv's imports, the two CPUs) runs before anything is stopped; the console hub is stopped for the measurement and
# started again on every exit (LEAD_STEPS=7 jetson_lead_morning.sh); a teleop or bench console started by hand, or the
# bench console unit active, stops the run first. The A2M12 scan service keeps running (the truck's normal load; its
# state is recorded). Results to $HW_OUT/compute_cost_<time>/. Exit 0 when every step ran and wrote its numbers.
# COST_CPUS (default 4,5): the two Jetson CPUs -- slam_toolbox and its bridge on the first, the driver on the second.
# No sudo; ssh through jetson_lib.sh (sshpass -e).
set -u
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
hw="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
UNIT=forklift-console
WS1_RUN=/home/projects/forklift/test_runs/slam_window_pr2/clean_line2_s39_w0.5/run
FILES=(slam_records.json slam_log.npz)
IN="$HW_OUT/cost_inputs/clean_line2_s39"
CPUS="${COST_CPUS:-4,5}"
[[ "$CPUS" =~ ^[0-9]+,[0-9]+$ ]] || { echo "COST_CPUS must be two CPU numbers like 4,5, got '$CPUS'"; exit 2; }
SOURCES=(tools/insert_depth_bench.py tools/slam_cost_table.py tools/slam_remap_drive.py tools/slam_cost_summary.py
         tools/slam_cost_container.sh deploy/slurm/slam_cost_replay.sbatch
         src/forklift_core/localization/insert_depth.py src/forklift_core/localization/slam_link.py
         ros2/src/forklift_ros/forklift_ros/isaac_slam_bridge.py
         ros2/src/forklift_bringup/config/slam_toolbox_isaac_online.yaml
         tests/fixtures/insert_depth/b2a_s3_s40.npz tests/fixtures/insert_depth/b2a_s3_s40.reference.json)

case "${1:-}" in
  prep)
    mkdir -p "$IN"
    for f in "${FILES[@]}"; do
      ssh -o ClearAllForwardings=yes ws1 "cat $WS1_RUN/$f" > "$IN/$f.part" && mv "$IN/$f.part" "$IN/$f" \
        || { echo "copy of $f from ws1 failed"; exit 1; }
      there="$(ssh -o ClearAllForwardings=yes ws1 "sha256sum $WS1_RUN/$f" | cut -d' ' -f1)"
      here="$(sha256sum "$IN/$f" | cut -d' ' -f1)"
      [[ "$here" == "$there" ]] || { echo "copy of $f differs from ws1"; exit 1; }
    done
    (cd "$IN" && sha256sum "${FILES[@]}" > SHA256SUMS)
    echo "prepared $IN"; cat "$IN/SHA256SUMS"; exit 0 ;;
  run) ;;
  *) echo "usage: HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh prep|run"; exit 2 ;;
esac

[[ -s "$IN/SHA256SUMS" ]] && (cd "$IN" && sha256sum -c --quiet SHA256SUMS) \
  || { echo "no checked inputs in $IN: run prep first"; exit 2; }
RUN="$HW_OUT/compute_cost_$(date +%Y%m%d_%H%M%S)"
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

state="$(jssh "hub=\$(systemctl --user show -p MainPID --value $UNIT 2>/dev/null); for p in \$(pgrep -u \"\$(id -u)\" -f 'tools/[t]eleop_bridge.py|tools/[b]ench_console.py'); do [ \"\$(ps -o ppid= -p \$p | tr -d ' ')\" = \"\$hub\" ] || { echo manual; exit 0; }; done; [ \"\$(systemctl --user is-active forklift-bench-console 2>/dev/null)\" = active ] && { echo bench; exit 0; }; systemctl --user is-active $UNIT" 2>/dev/null | tail -1 || true)"
echo "console before: $state" | tee -a "$log"
[[ "$state" != manual && "$state" != bench ]] \
  || { echo "not run: a console started by hand or the bench console is running ($state)" | tee -a "$log"; exit 2; }

jsync 2>&1 | tee -a "$log"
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
echo "PREFLIGHT_EXIT $fail"
REMOTE
[[ "$(sed -n 's/^PREFLIGHT_EXIT \([0-9]*\)$/\1/p' "$log" | tail -1)" == 0 ]] \
  || { echo "not run: the preflight failed (above); nothing was stopped" | tee -a "$log"; exit 2; }

restore() {
  if [[ "$state" == active ]]; then
    echo "starting the console hub again (LEAD_STEPS=7)" | tee -a "$log"
    HW_DAY="${HW_DAY:-2026-11-17}" LEAD_STEPS=7 bash "$hw/jetson_lead_morning.sh" 2>&1 | tail -4 | tee -a "$log"
    echo "console after: $(jssh "systemctl --user is-active $UNIT" 2>/dev/null | tail -1)" | tee -a "$log"
  fi
}
trap restore EXIT
jssh "systemctl --user stop $UNIT" 2>&1 | tee -a "$log"
now="$(jssh "systemctl --user is-active $UNIT" 2>/dev/null | tail -1 || true)"
[[ "$now" == inactive || "$now" == failed ]] || { echo "not run: the console hub is $now" | tee -a "$log"; exit 2; }

jssh "IMG='$IMG' CPUS='$CPUS' bash -s" <<'REMOTE' 2>&1 | tee -a "$log"
set -u
cd ~/forklift || exit 1
O=~/ccost/$(date +%H%M%S); mkdir -p "$O"
echo "OUT $O"
rc=0
envrec() {
  { echo "== $1 $(date -Is)"; nvpmodel -q 2>&1 | head -3
    for z in /sys/class/thermal/thermal_zone*; do echo "temp $(cat $z/type) $(cat $z/temp)"; done
    for c in /sys/devices/system/cpu/cpu[0-9]*; do echo "freq $(basename $c) $(cat $c/cpufreq/scaling_cur_freq 2>/dev/null)"; done
    echo "load $(cat /proc/loadavg)"; echo "scan_service $(systemctl --user is-active forklift-scan 2>/dev/null)"
  } >> "$O/env.txt"
}
envrec bench_before
PYTHONPATH=src .venv/bin/python tools/insert_depth_bench.py tests/fixtures/insert_depth/b2a_s3_s40.npz --draws 5 \
  --json "$O/bench.json" || { echo "STEP_FAIL bench"; rc=1; }
envrec bench_after
k=0
for w in 0.5 0.8 0.8 0.5; do
  k=$((k+1)); sets=; [ $w = 0.8 ] && sets=correlation_search_space_dimension=0.8
  envrec "r${k}_w${w}_before"
  SPARSE_MIN_RETURNS=150 SLAM_IMAGE="$IMG" VENV_PY="$PWD/.venv/bin/python" taskset -c "$CPUS" \
    bash deploy/slurm/slam_cost_replay.sbatch "$O/r${k}_w$w" ~/ccost/in "$sets" --noise-seed 39 \
    > "$O/r${k}_w$w.log" 2>&1 || { echo "STEP_FAIL replay r${k}_w$w"; rc=1; }
  envrec "r${k}_w${w}_after"
done
PYTHONPATH=src .venv/bin/python tools/slam_cost_table.py "$O"/r1_w0.5 "$O"/r2_w0.8 "$O"/r3_w0.8 "$O"/r4_w0.5 \
  --reference tools/hwday/compute_cost_ws1_reference.json --json "$O/table.json" || { echo "STEP_FAIL table"; rc=1; }
echo "COST_EXIT $rc"
REMOTE
out="$(sed -n 's/^OUT \(\/[A-Za-z0-9_./-]*\)$/\1/p' "$log" | tail -1)"
if [[ -n "$out" ]]; then jssh "tar -C $out -cf - ." | tar -xf - -C "$RUN" || echo "copy back of $out failed" | tee -a "$log"; fi
rc="$(sed -n 's/^COST_EXIT \([0-9]*\)$/\1/p' "$log" | tail -1)"
if [[ "$rc" == 0 && -s "$RUN/bench.json" && -s "$RUN/table.json" ]]; then
  echo "DONE tree $head_rev; results in $RUN (numbers to the lead)" | tee -a "$log"; exit 0
fi
echo "FAIL COST_EXIT ${rc:-none}; log $log" | tee -a "$log"
exit 1
