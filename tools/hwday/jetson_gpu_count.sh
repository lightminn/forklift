#!/usr/bin/env bash
# WARNING: jsync overwrites the Jetson's ~/forklift with this main tree -- if the Jetson holds hand edits not yet on main
# (real-truck values edited there), get them merged into main first, or they are lost.
# 2026-12-09 (plan docs/plans/2026-12-09-gpu-ransac-count.md 5): the GPU RANSAC count's hash table and times on the
# truck's Jetson, from the laptop, after `jetson_gpu.sh check`, `install` and `smoke` passed.
#   HW_DAY=<day> bash tools/hwday/jetson_gpu_count.sh
# Run it from the main checkout at origin/main without tracked edits (tools/hwday/sync_main.sh first): that tree is
# copied to the Jetson (jsync), and before any read the Jetson's imported sources of the reads (ransac_gpu,
# instance_fit, geometric_proposals, bundled_recognition, bundled_decision, read_pool and the two table scripts) are
# hashed against `git show HEAD:<path>` here -- a stale or partial copy stops the run (Codex plan round 1 P2-4).
# The console hub (and its teleop console) is stopped for the reads; if it was running, it is started again on every exit, success or not,
# through `LEAD_STEPS=7 jetson_lead_morning.sh` (the NTP settle wait and the port check). A console started by hand
# stops the run before anything is read.
# On the Jetson, on the capture matching EQUAL_CAP (default */rehearsal_20261207_1940/cap) under ~/recog_runs,
# ~/forklift or ~/data, with docs/validation/2026-12-09-gpu-ransac-count/gpu_table.py:
#   1 operate off / on with BLAS 1 (the pool's children) and the default threads (a parent read); compare and times
#   2 operate on --verify-counts (BLAS 1): every GPU call's count vector against the CPU loop's
#   3 pool: the windows read by a real 3-child ReadPool with the GPU on, against the CPU in the same run
# Everything is copied back to $HW_OUT/gpu_count_<time>/. Exit 0 only when every step passed. No sudo; ssh through
# jetson_lib.sh (sshpass -e).
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
hw="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
UNIT=forklift-console  # the console hub, running the teleop console as its child
CAP="${EQUAL_CAP:-*rehearsal_20261207_1940/cap}"
RUN="$HW_OUT/gpu_count_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"
log="$RUN/log.txt"
SOURCES=(src/forklift_core/perception/ransac_gpu.py src/forklift_core/perception/instance_fit.py
         src/forklift_core/perception/geometric_proposals.py src/forklift_core/perception/bundled_recognition.py
         src/forklift_core/perception/bundled_decision.py src/forklift_core/live/read_pool.py
         docs/validation/2026-12-09-gpu-ransac-count/gpu_table.py
         docs/validation/2026-12-09-gpu-ransac-count/gpu_pool_child.py)

git -C "$HW_REPO" fetch -q origin 2>/dev/null || echo "git fetch failed: comparing with the local origin/main"
head_rev="$(git -C "$HW_REPO" rev-parse --short HEAD)"
if [[ "$(git -C "$HW_REPO" rev-parse HEAD)" != "$(git -C "$HW_REPO" rev-parse origin/main)" ]] \
    || ! git -C "$HW_REPO" diff --quiet HEAD --; then
  echo "checkout $head_rev is not a clean origin/main (tools/hwday/sync_main.sh first)" | tee "$log"; exit 2
fi
want="${JETSON_HOSTNAME:-forklift-jetson}"
got="$(jssh hostname)"
[[ "$got" == "$want" ]] || { echo "$JHOST is '$got', not '$want'" | tee "$log"; exit 2; }
echo "target $JHOST ($got), tree $head_rev, results $RUN" | tee "$log"

state="$(jssh "hub=\$(systemctl --user show -p MainPID --value $UNIT 2>/dev/null); for p in \$(pgrep -u \"\$(id -u)\" -f 'tools/[t]eleop_bridge.py'); do [ \"\$(ps -o ppid= -p \$p | tr -d ' ')\" = \"\$hub\" ] || { echo manual; exit 0; }; done; systemctl --user is-active $UNIT" 2>/dev/null | tail -1 || true)"
echo "teleop console before: $state" | tee -a "$log"
[[ "$state" != manual ]] || { echo "not run: a teleop console started by hand is running" | tee -a "$log"; exit 2; }
restore() {
  if [[ "$state" == active ]]; then
    echo "starting the teleop console again (LEAD_STEPS=7)" | tee -a "$log"
    HW_DAY="${HW_DAY:-2026-11-17}" LEAD_STEPS=7 bash "$hw/jetson_lead_morning.sh" 2>&1 | tail -4 | tee -a "$log"
  fi
}
trap restore EXIT

jsync 2>&1 | tee -a "$log"
# the Jetson's sources against this commit, before anything is read
for f in "${SOURCES[@]}"; do
  here="$(git -C "$HW_REPO" show "HEAD:$f" | sha256sum | cut -d' ' -f1)"
  there="$(jssh "sha256sum ~/forklift/$f" | cut -d' ' -f1)"
  [[ "$here" == "$there" ]] || { echo "SOURCE DIFFERS $f (Jetson ${there:-missing})" | tee -a "$log"; exit 2; }
done
imported="$(jssh "cd ~/forklift && PYTHONPATH=src:. .venv/bin/python -c 'import forklift_core.perception.ransac_gpu as m; print(m.__file__)'")"
[[ "$imported" == */forklift/src/forklift_core/perception/ransac_gpu.py ]] \
  || { echo "the Jetson imports ransac_gpu from '$imported'" | tee -a "$log"; exit 2; }
echo "sources match $head_rev; import $imported" | tee -a "$log"

jssh "systemctl --user stop $UNIT" 2>&1 | tee -a "$log"
now="$(jssh "systemctl --user is-active $UNIT" 2>/dev/null | tail -1 || true)"
[[ "$now" == inactive || "$now" == failed ]] || { echo "not run: the teleop console is $now" | tee -a "$log"; exit 2; }

set +e
jssh "TREE_REV=$head_rev CAP_PATTERN='$CAP' bash -s" <<'REMOTE' 2>&1 | tee -a "$log"
set -u
cd ~/forklift || exit 1
CAP=$(find ~/recog_runs ~/forklift ~/data -maxdepth 7 -type d -path "$CAP_PATTERN" 2>/dev/null | head -1)
[ -n "$CAP" ] || { echo "NO_CAP $CAP_PATTERN"; exit 2; }
echo "CAP $CAP"
export TREE_REV
S=docs/validation/2026-12-09-gpu-ransac-count/gpu_table.py
O=~/gpu_count_$(date +%Y%m%d_%H%M%S); mkdir -p "$O"
echo "OUT $O"
PY=.venv/bin/python
rc=0
step() { echo "== $*"; env "$@" || { echo "STEP_FAIL $*"; rc=1; }; }
for v in off on; do
  step OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src:. $PY $S operate "$CAP" --variant $v --json "$O/blas1_$v.json"
  step -u OMP_NUM_THREADS -u OPENBLAS_NUM_THREADS PYTHONPATH=src:. $PY $S operate "$CAP" --variant $v --json "$O/default_$v.json"
done
for b in blas1 default; do
  step PYTHONPATH=src:. $PY $S compare "$O/${b}_off.json" "$O/${b}_on.json"
  PYTHONPATH=src:. $PY $S times "$O/${b}_off.json" "$O/${b}_on.json" | tee "$O/${b}_times.json"
done
step OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src:. $PY $S operate "$CAP" --variant on --verify-counts --json "$O/verify.json"
step PYTHONPATH=src:. $PY $S pool "$CAP" --json "$O/pool.json"
echo "GPU_COUNT_EXIT $rc"
REMOTE
out="$(sed -n 's/^OUT \(\/[A-Za-z0-9_./-]*\)$/\1/p' "$log" | tail -1)"
if [[ -n "$out" ]]; then jssh "tar -C $out -cf - ." | tar -xf - -C "$RUN" || echo "copy back of $out failed" | tee -a "$log"; fi
rc="$(sed -n 's/^GPU_COUNT_EXIT \([0-9]*\)$/\1/p' "$log" | tail -1)"
zero="$(grep -cE '"different": 0[,}]' "$log")"
if [[ "$rc" == 0 ]] && (( zero == 2 )); then echo "PASS tree $head_rev; tables in $RUN" | tee -a "$log"; exit 0; fi
echo "FAIL GPU_COUNT_EXIT ${rc:-none}, compares at different 0: $zero of 2; log $log" | tee -a "$log"
exit 1
