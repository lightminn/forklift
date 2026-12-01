#!/usr/bin/env python3
"""A compact copy of the batch's summaries for the results document (no per-tick or per-cell lists except the pooled
cell medians), plus each N / O session's mission failures from its result.json and each S session's row.

    python compact.py SUMMARY_NO.json RELOC_line_m.json RELOC_random_m.json JUDGE_line_m.json JUDGE_random_m.json > OUT.json
"""

import json
import sys
from pathlib import Path

import numpy as np

KEEP = ("failure", "within", "within_no_observe", "ticks", "tick_s", "applied", "applied_no_observe", "observe_ticks",
        "ate_rmse_m", "ate_aligned_rmse_m", "path_m", "rpe", "motion", "loaded", "empty", "response", "odometry",
        "correction_jumps", "missions", "docking", "prefix")


def main(argv) -> None:
    summary = json.loads(Path(argv[0]).read_text())
    sessions, cells = [], {}
    for s in summary["sessions"]:
        m = s["metrics"]
        row = {k: s[k] for k in ("arm", "scene", "seed", "status")}
        row.update({k: m.get(k) for k in KEEP if k in m})
        drift = m.get("drift") or {}
        row["drift"] = {"applied_slope_m_per_min": drift.get("applied_slope_m_per_min"),
                        "odometry_slope_m_per_min": drift.get("odometry_slope_m_per_min"),
                        "time_bins": drift.get("time_bins"), "path_bins": drift.get("path_bins")}
        result = Path(s["run"]) / "result.json"
        if result.exists():
            r = json.loads(result.read_text())
            row["live_failures"] = [{k: f.get(k) for k in ("time_s", "phase", "reason")} for f in r.get("live_failures") or []]
        row["exposure_common"] = s.get("exposure_common")
        sessions.append(row)
        for key, errs in (m.get("cells") or {}).items():
            cells.setdefault(f"{s['arm']}|{s['scene']}", {}).setdefault(key, []).extend(errs)
    pooled = {k: {c: [float(np.median(v)), len(v)] for c, v in d.items()} for k, d in cells.items()}
    out = {"sessions": sessions, "arms": summary["arms"], "change": summary.get("change"), "cells_median_n": pooled}
    for scene, reloc, judge in (("line_m", argv[1], argv[3]), ("random_m", argv[2], argv[4])):
        out[f"reloc_{scene}"] = json.loads(Path(reloc).read_text())
        out[f"reloc_rows_{scene}"] = [{k: r.get(k) for k in ("id", "stratum", "start", "class", "started", "outcome",
                                                              "pose_class", "error_m", "error_rad", "hold_ok",
                                                              "matcher_stage_max_s", "bridge_stage_s", "attempts")}
                                      for r in json.loads(Path(judge).read_text())["rows"]]
    print(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main(sys.argv[1:])
