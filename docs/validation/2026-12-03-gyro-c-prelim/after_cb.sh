#!/bin/bash
# After one C-b bundle: bundle statuses, each pair's attempt_state (A0 / missing / external; no metric values),
# run sizes, and the keep list (judge inputs, left in place) for the cleanup session.
#   bash after_cb.sh NAME        (list RUNS_NAME.jsonl, bundle bundles/NAME)
# Exits non-zero, and writes no keep list, when a run that started lacks a judge input or the bundle's evidence is
# missing (Codex prelim r7 P2). A run recorded time_left (never started) is listed apart, not kept. A pair is read
# with the run names of this list (an _rN re-run reads its own folders) and with external "bundle_infra" for a run
# whose last try the bundle recorded infra_failed (Codex r7 P3); pairs whose other arm ran in an earlier list are read
# from that arm's first-attempt folder.
set -euo pipefail
B=$1
S=/home/projects/forklift/snapshots/gv5c_bd566f9a
W=/home/projects/forklift/test_runs/gyro_v5_c_prelim
cd "$S"
/home/projects/forklift/.venv/bin/python - "$B" "$W" <<'EOF'
import json, re, sys
from pathlib import Path
sys.path.insert(0, ".")
from tools import gyro_v5_judge as J
b, W = sys.argv[1], Path(sys.argv[2])
bd = W / "bundles"
status = {}
for l in open(bd / b / "results.jsonl"):
    d = json.loads(l)
    status[d["name"]] = d  # the last line of a run is its last try
    print("run", d.get("name"), d.get("attempt"), d.get("status"), d.get("rc"))
judge_scene = {"line_1": "line_1_m", "line_2": "line_2_m", "aisle": "aisle_rack"}
names = [json.loads(l)["name"] for l in open(W / f"RUNS_{b}.jsonl")]
pat = re.compile(r"cb_(line_1|line_2|aisle)_s(\d+)_(steer|gyro)(_r\d+)?")
pairs = {}
for n in names:
    m = pat.fullmatch(n)
    pairs.setdefault((m.group(1), int(m.group(2)), m.group(4) or ""), {})[m.group(3)] = n
problems, not_started, keep = [], [], []
for n in names:
    st = status.get(n, {}).get("status")
    if st == "time_left":
        not_started.append(n)
        continue
    for f in ("run/result.json", "riib_defaults.txt"):
        p = W / "cb" / n / f
        (keep if p.is_file() and p.stat().st_size else problems).append(str(p))
for f in (bd / b / "results.jsonl", bd / b / "summary.json", bd / f"submit_{b}.txt"):
    (keep if f.is_file() else problems).append(str(f))
logs = sorted(str(p) for p in bd.glob(f"{b}-*.log"))
keep += logs if logs else []
if not logs:
    problems.append(f"{bd}/{b}-*.log")
for (scene, seed, suf), arms in pairs.items():
    out = {a: str(W / "cb" / (arms.get(a) or f"cb_{scene}_s{seed}_{a}")) for a in J.ARMS}
    ext = {a: ("bundle_infra" if (status.get(arms.get(a), {}).get("status") == "infra_failed") else None) for a in J.ARMS}
    if any(arms.get(a) in not_started for a in J.ARMS):
        print("pair", scene, seed, suf, "not started (time_left)")
        continue
    try:
        st = J.attempt_state("cb", {**out, "external": ext}, judge_scene[scene], seed, f"{scene}_s{seed}{suf}", Path("."))
        print("pair", scene, seed, suf, st["state"], st.get("diffs") or st.get("missing") or st.get("external"))
    except Exception as e:  # identity or reading problem: report, do not judge here
        problems.append(f"pair {scene} {seed}{suf}: {e}")
print("not started:", not_started)
if problems:
    print("PROBLEMS (no keep list written):", *problems, sep="\n  ")
    sys.exit(1)
(bd / f"keep_{b}.txt").write_text("".join(k + "\n" for k in keep))
print("keep", len(keep), "files")
EOF
# sizes of the run folders that exist (a time_left run has none; Codex r8 P3)
python3 -c "import json, os; [print('$W/cb/'+json.loads(l)['name']) for l in open('$W/RUNS_$B.jsonl') if os.path.isdir('$W/cb/'+json.loads(l)['name'])]" \
  | while IFS= read -r d; do du -sh "$d"; done | awk '{print $1}' | tr '\n' ' '; echo
df -h /home | tail -1
