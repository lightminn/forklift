"""C-b items of the preliminary C (registration docs/plans/2026-12-03-gyro-c-prelim.md section 6, C-a reduced).

tools/gyro_v5_judge.py's judge() refuses the short C-a list, so this runs exactly judge()'s C-b part: select_pairs("cb")
(9.5 re-run rules, spares, re-run cap), cb_items on drop and fill, _merge (different pass -> None), EXCLUDED_CAP (over
-> every Cb item None) and pending (re-runs still owed -> items held, None). It writes no 9.5 final conclusion.
C-a pairs are classified with attempt_state only (state, metrics), never judged.

    python cb_judge.py --repo SNAP --runs RUNS.json [--json out.json]

RUNS.json: the judge's run-list format (gyro_v5_runs/1) with "cb" complete and "ca" holding only the pairs run.
"""
import argparse
import json
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--repo", type=Path, required=True)
ap.add_argument("--runs", type=Path, required=True)
ap.add_argument("--json", type=Path)
args = ap.parse_args()
sys.path.insert(0, str(args.repo))
from tools import gyro_v5_judge as J  # noqa: E402

runs = json.loads(args.runs.read_text())
if runs.get("format") != J.FORMAT:
    raise SystemExit(f"not a {J.FORMAT} run list")

sel = J.select_pairs("cb", runs.get("cb") or [], args.repo)
merged = J._merge(J.cb_items(sel["judged"], "drop"), J.cb_items(sel["judged"], "fill"))
over = len(sel["excluded"]) > J.EXCLUDED_CAP["cb"]
held = bool(sel["pending"])
cb = {"judged_pairs": len(sel["judged"]), "excluded": [list(x) for x in sel["excluded"]], "excluded_over_cap": over,
      "pending": sel["pending"], "reruns_left": sel["reruns_left"], "notes": sel["notes"],
      "items": {n: (None if over or held else merged[n]["pass"]) for n in ("Cb1", "Cb2", "Cb3", "Cb4")},
      "items_detail": merged, "per_scene": J.per_scene(sel["judged"]), "runs": J.run_records(sel["judged"]),
      "status": "재실행 대기" if held else "계산됨"}

# C-a: per attempt state and metrics only (registration 6: trend only, no Ca1-Ca3)
ca = []
for e in runs.get("ca") or []:
    for i, a in enumerate(e.get("attempts") or []):
        st = J.attempt_state("ca", a, e["scene"], e["seed"], f"{e['scene']}_s{e['seed']}#{i}", args.repo)
        ca.append({"scene": e["scene"], "seed": e["seed"], "attempt": i, **st, "note": a.get("note")})

text = json.dumps(J._jsonable({"preliminary": "G4 전 예비 C", "cb": cb, "ca_attempts": ca}), indent=1, default=str)
print(text)
if args.json:
    args.json.write_text(text)
