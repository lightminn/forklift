#!/bin/bash
# TEST ONLY: a folder of one's own from a mock day's map and registration, for mock_ops.sbatch (a run may write DIR: what
# is placed on the map, the logs). Run it from the throw-away copy of the repository that will run (no .git): its
# config/real is filled as the mock day's was, for the same registered site.
#   bash tests/integration/mock_day/copy_day.sh DAY/j NEW/j [WAS]   NEW/j must not be there yet
# WAS: where DAY/j was when it was made, for one brought from another machine (its pointer names that path).
set -eu
[ -e .git ] && { echo "run it from a copy without .git"; exit 2; }
from=$(realpath -e "$1"); [ ! -e "$2" ] || { echo "$2 is there already"; exit 2; }
PY=${VENV_PY:-/home/projects/forklift/.venv/bin/python}
mkdir -p "$2"; to=$(realpath -e "$2")
mkdir -p "$to"/{home,log,world,new}
cp -a "$from/home/maps" "$to/home/maps"
rm -rf "$to/home/maps/placements"  # nothing is placed on the map yet
"$PY" - "${3:-$from}" "$to" <<'P'
import json, sys
from pathlib import Path
src, dst = sys.argv[1:]
at = Path(dst) / "home/maps/current_site.json"
d = json.loads(at.read_text())
moved = {k: dst + v[len(src):] if isinstance(v, str) and v.startswith(src + "/") else v for k, v in d.items()}
assert sum(moved[k] != d[k] for k in d) == 5, "the pointer's five paths"
at.write_text(json.dumps(moved, indent=1, sort_keys=True) + "\n")
P
export MOCK_DAY_BENCH=$to/new/bench.json PYTHONPATH=$(pwd)/src
"$PY" tests/integration/mock_day/truck_config.py day1
"$PY" tests/integration/mock_day/truck_config.py s10 "$to/home/maps"
"$PY" - "$to/home/maps" <<'P'
import inspect, sys
from forklift_core.live import site_pointer as s
print("pointer:", s.read_pointer(sys.argv[1])["registration_id"])
P
echo "ready: $to"
