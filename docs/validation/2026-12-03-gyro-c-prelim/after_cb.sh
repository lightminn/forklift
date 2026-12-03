#!/bin/bash
# After one C-b batch: bundle statuses, each pair's attempt_state (A0 / missing / external; no metric values),
# run sizes, and the keep list (judge inputs, left in place) for the cleanup session.
#   bash after_cb.sh cbN
set -uo pipefail
B=$1
S=/home/projects/forklift/snapshots/gv5c_bd566f9a
W=/home/projects/forklift/test_runs/gyro_v5_c_prelim
cd "$S"
/home/projects/forklift/.venv/bin/python - "$B" "$W" <<'EOF'
import json, sys
from pathlib import Path
sys.path.insert(0, ".")
from tools import gyro_v5_judge as J
sys.path.insert(0, "docs/validation/2026-12-03-gyro-c-prelim")
import make_runs as M
b, W = sys.argv[1], Path(sys.argv[2])
for l in open(W / "bundles" / b / "results.jsonl"):
    d = json.loads(l)
    print("run", d.get("name"), d.get("attempt"), d.get("status"), d.get("rc"))
judge_scene = {"line_1": "line_1_m", "line_2": "line_2_m", "aisle": "aisle_rack"}
import re
names = [json.loads(l)["name"] for l in open(W / f"RUNS_{b}.jsonl")]
pairs = []
for n in names:
    m = re.fullmatch(r"cb_(line_1|line_2|aisle)_s(\d+)_(steer|gyro)(_r\d+)?", n)
    if (m.group(1), int(m.group(2))) not in pairs:
        pairs.append((m.group(1), int(m.group(2))))
dirs = [str(W / "cb" / n) for n in names]
for scene, seed in pairs:
    out = {a: str(W / "cb" / f"cb_{scene}_s{seed}_{a}") for a in J.ARMS}
    try:
        st = J.attempt_state("cb", out, judge_scene[scene], seed, f"{scene}_s{seed}", Path("."))
        print("pair", scene, seed, st["state"], st.get("diffs") or st.get("missing") or st.get("external"))
    except Exception as e:  # identity or reading problem: report, do not judge here
        print("pair", scene, seed, "ERROR", e)
keep = []
for d in dirs:
    keep += [f"{d}/run/result.json", f"{d}/riib_defaults.txt"]
bd = W / "bundles"
keep += [str(bd / b / "results.jsonl"), str(bd / b / "summary.json"), str(bd / f"submit_{b}.txt")]
keep += sorted(str(p) for p in bd.glob(f"{b}-*.log"))
(bd / f"keep_{b}.txt").write_text("".join(k + "\n" for k in keep if Path(k).exists()))
missing = [k for k in keep if not Path(k).exists()]
print("keep", len(keep), "files; missing:", missing)
print("dirs", " ".join(dirs))
EOF
du -sh $(python3 -c "import json; print(' '.join('$W/cb/'+json.loads(l)['name'] for l in open('$W/RUNS_$B.jsonl')))") | awk '{print $1}' | tr '\n' ' '; echo
df -h /home | tail -1
