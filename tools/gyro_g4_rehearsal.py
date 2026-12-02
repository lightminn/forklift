"""Rehearse the G4 gyro model fit on the 2026-10-23 desk record (gyro plan v5, docs/plans/2026-10-21-gyro-heading-odometry.md
9.2): does a cold 30- or 60-minute record, written as a ``tools/imu_record.py`` file and fitted with
``--detrend-warmup``, give the model the whole 2.2 h record gives?

1. the whole run directory, the 10-27 way (settled from 1800 s) -> ``full.yaml`` (compared with the committed model);
2. for each ``--first-s``: the run's first N seconds written as an ``imu_record/1`` file (``rows_from_static_chunk``,
   chunk by chunk; host time is the wall clock, as the header says) and fitted with ``--detrend-warmup
   --settled-from-s 0`` -> ``first_<N>.yaml``; the same seconds fitted from the arrays directly must agree (the file
   path adds nothing);
3. ``summary.json``: the model values side by side.

    python tools/gyro_g4_rehearsal.py <run dir> --out-dir <dir> [--first-s 1800 3600]
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fit_gyro_static as fit  # noqa: E402

from forklift_core.sensors.imu_record import SCHEMA, rows_from_static_chunk  # noqa: E402

KEYS = ("initial_bias_dps", "temperature_dps", "temperature_s", "random_walk_dps_rts", "noise_dps_rthz", "lsb_dps")


def write_first(run: Path, out: Path, first_s: float) -> int:
    """The run's first ``first_s`` seconds (device time) as an imu_record/1 file; returns the gyro rows written."""
    chunks = sorted(glob.glob(str(run / "chunk_*.npz")))
    t0 = None
    n = 0
    with open(out, "x", encoding="utf-8") as fh:
        header = None
        for f in chunks:
            d = np.load(f)
            g, a = d["gyro"], d["accel"]
            if t0 is None:
                t0 = float(g[0, 1])
            # device time from frame_timestamp, unwrapped per run by fit.device_seconds: the first hour never wraps
            keep_g = (g[:, 1] - t0) * 1e-6 < first_s
            keep_a = (a[:, 1] - t0) * 1e-6 < first_s
            if not keep_g.any():
                break
            h, rows = rows_from_static_chunk(g[keep_g], a[keep_a], source=str(run))
            if header is None:
                header = h
                fh.write(json.dumps(h) + "\n")
            for r in rows:
                fh.write(json.dumps(r) + "\n")
            n += int(keep_g.sum())
        fh.write(json.dumps({"t": "footer", "stop": "seconds", "note": f"first {first_s} s of {run}"}) + "\n")
    assert header is not None and header["schema"] == SCHEMA
    return n


def model_values(path: Path) -> dict:
    data = yaml.safe_load(path.read_text())
    return {k: data[k] for k in KEYS}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", type=Path)
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--first-s", type=float, nargs="+", default=[1800.0, 3600.0])
    ap.add_argument("--committed", type=Path, default=Path("config/gyro_model_d435i_static_20261023.yaml"))
    args = ap.parse_args(argv)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    out = args.out_dir
    fit.main([str(args.run), "--out-json", str(out / "full.json"), "--out-model", str(out / "full.yaml")])
    summary = {"run": str(args.run), "full": model_values(out / "full.yaml")}
    if args.committed.exists():
        summary["committed"] = model_values(args.committed)
        summary["full_equals_committed"] = summary["full"] == summary["committed"]
    t_all, rates_all = fit.load_run(args.run)
    for first in args.first_s:
        rec = out / f"first_{int(first)}.jsonl"
        if rec.exists():
            rec.unlink()
        rows = write_first(args.run, rec, first)
        fit.main([str(rec), "--out-json", str(out / f"first_{int(first)}.json"),
                  "--out-model", str(out / f"first_{int(first)}.yaml"), "--detrend-warmup", "--settled-from-s", "0",
                  "--no-depth", "--waive"])  # a converted desk file: no depth, no serial -- the check's reasons kept
        sel = t_all < first
        up = np.asarray(json.loads((out / f"first_{int(first)}.json").read_text())["up_axis"]["up"])
        cols = np.column_stack((rates_all[sel], rates_all[sel] @ up))  # the file fit's columns: x, y, z and up
        direct = fit.analyse(t_all[sel], cols, settled_from_s=0.0, detrend=True, names=(*fit.AXES, "up"))
        dv, _ = fit.model_from(direct, "direct")
        fv = model_values(out / f"first_{int(first)}.yaml")
        summary[f"first_{int(first)}"] = {"gyro_rows": rows, "model": fv,
                                          "file_path_equals_arrays": {k: fv[k] == dv[k] for k in KEYS},
                                          "up_axis": json.loads((out / f"first_{int(first)}.json").read_text())["up_axis"],
                                          "record_check": json.loads((out / f"first_{int(first)}.json").read_text())
                                          ["meta"].get("record_check")}
        rec.unlink()  # the file was the path under test; the run directory stays the raw data
    # the file fits take the warm-up from the vehicle-yaw ("up") axis; the whole run's npz has no accelerometer path,
    # so its up-axis warm-up is fitted here with the up of the longest file fit, for a like-with-like comparison
    longest = f"first_{int(max(args.first_s))}"
    up = np.asarray(summary[longest]["up_axis"]["up"])
    summary["full_up_warm_up"] = fit.warm_up_exponential(t_all, rates_all @ up)
    summary["file_up_warm_up"] = {f"first_{int(f)}": json.loads((out / f"first_{int(f)}.json").read_text())
                                  ["axes"]["up"]["warm_up_exponential"] for f in args.first_s}
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
