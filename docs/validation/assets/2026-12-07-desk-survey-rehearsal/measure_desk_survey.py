"""The desk survey rehearsal's measurement (docs/validation/2026-12-07-desk-survey-rehearsal.md): the STATE delay bound
inside the survey window, how many STATEs the build keeps (odom_history.odom_entry's ``included``), STATEs per host
read, and the build's scan choice (survey_build.SurveyInputs.sends) at the run's STATE delay bound and at a looser one.

Run from the repository root with the repository's settings, the record given by path (``.jsonl`` or ``.jsonl.zst``):

    PYTHONPATH=src python docs/validation/assets/2026-12-07-desk-survey-rehearsal/measure_desk_survey.py \\
        docs/validation/assets/2026-12-07-desk-survey-rehearsal/desk_s2_survey.jsonl.zst [--also-bound-s 0.1]
"""

from __future__ import annotations

import argparse
import collections
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools"))

import real_survey_build as rsb  # noqa: E402

from forklift_core.live.real_run import RUN_STATE_DELAY_S  # noqa: E402
from forklift_core.live.survey_build import SurveyInputs  # noqa: E402


def plain(path: Path, tmp: Path) -> Path:
    if path.suffix != ".zst":
        return path
    if shutil.which("zstd") is None:
        sys.exit("zstd is needed for a .zst record")
    out = tmp / path.with_suffix("").name
    with open(out, "wb") as f:
        subprocess.run(["zstd", "-dc", str(path)], stdout=f, check=True)
    return out


def measure(record: Path, bounds) -> dict:
    rows = [json.loads(line) for line in open(record, encoding="utf-8")]
    start = next(r["host_ns"] for r in rows if r.get("t") == "survey_start")
    end = next(r["host_ns"] for r in rows if r.get("t") == "survey_end")
    states = [r for r in rows if r.get("t") == "state" and not r.get("after_end")]
    win = [r for r in states if start - 2e9 <= r["host_ns"] <= end]  # the start still is looked for from the button
    d = np.array([r["delay_bound_s"] for r in win if r.get("delay_bound_s") is not None]) * 1e3
    per_read = collections.Counter(collections.Counter(r["host_ns"] for r in win).values())
    out = {"window_s": round((end - start) / 1e9, 2), "states": len(win), "with_bound": int(d.size),
           "delay_ms": {k: round(float(v), 2) for k, v in zip(("min", "p50", "p90", "p99", "max"),
                                                                np.percentile(d, [0, 50, 90, 99, 100]), strict=True)},
           "over_bound": int((d > RUN_STATE_DELAY_S * 1e3).sum()),
           "states_per_read": {int(k): v for k, v in sorted(per_read.items())}, "choice": {}}
    s = rsb.load_settings(REPO / "config/real/vehicle.yaml", REPO / "config/real/lidar.yaml")
    for b in bounds:
        inp = SurveyInputs([record], vehicle=s.vehicle, params=s.params, lidar_cfg=s.lidar_cfg, origin_rear=(0, 0, 0),
                           rear_offset_m=s.rear_offset_m, state_delay_s=b)
        tr = inp.tracks[0]
        e = [x for x in tr.entries if tr.sec(start) - 2 <= x[1] <= tr.sec(end)]
        sent = list(inp.sends())
        out["choice"][str(b)] = {"included": round(sum(1 for x in e if x[4]) / len(e), 4), "sent": len(sent),
                                 "counts": dict(inp.counts), "problems": [list(p) for p in inp.problems]}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("record", type=Path)
    ap.add_argument("--also-bound-s", type=float, action="append", default=[])
    a = ap.parse_args(argv)
    with tempfile.TemporaryDirectory() as tmp:
        print(json.dumps(measure(plain(a.record, Path(tmp)), [RUN_STATE_DELAY_S, *a.also_bound_s]), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
