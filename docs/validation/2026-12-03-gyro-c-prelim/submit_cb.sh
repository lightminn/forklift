#!/bin/bash
# Submit one C-b list of the preliminary C as ONE bundle job (its own OUT): the list's runs in waves of 3.
# (Two jobs on one list need to overlap in time: cb2's second job started after the first had ended, the first left
#  3 runs as time_left and the second refused the shared OUT -- 2026-12-03.)
#   bash submit_cb.sh NAME      (list RUNS_NAME.jsonl, OUT bundles/NAME)
set -euo pipefail
B=$1
S=/home/projects/forklift/snapshots/gv5c_bd566f9a
W=/home/projects/forklift/test_runs/gyro_v5_c_prelim
L=$W/RUNS_$B.jsonl
O=$W/bundles/$B
test -f "$L.preflight.json"
test ! -e "$O/summary.json"
N=$(wc -l < "$L")
df -h /home | tail -1
squeue -h -o "%i %u %j %T %C"
mkdir -p "$O"
cd "$S"
SZ=$(python3 tools/isaac_bundle.py sizes riib --runs "$N" --run-min 75 2>/dev/null)
echo "sizes: $SZ"
BUNDLE_ARGS="--retries 2 --run-est-min 75" \
  sbatch --parsable $SZ --job-name=gv5c_$B --output=$W/bundles/$B-%j.log \
  deploy/slurm/isaac_bundle.sbatch "$L" "$O" riib
