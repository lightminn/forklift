#!/usr/bin/env python3
"""The insert-depth check's time on this computer (docs/plans/2026-12-11-jetson-compute-cost.md 2.1): a recorded P0 /
end scan pair (``p0``, ``end``: 1600 ranges each, ``odom``: the odometry's travel along the axis) measured with
``measure_insertion`` under the run's range noise, one draw per seed.

    insert_depth_bench.py FIXTURE.npz [--draws N] [--json OUT] [--time-limit-s S] [--block-scipy] [--block-numba]
    insert_depth_bench.py FIXTURE.npz --write-reference      the draws' results beside the fixture (.reference.json)

Written: the neighbour search that ran (scipy's k-d ``tree``, the compiled ``numba`` search or the ``brute`` force) and scipy's version or import error, the
first call's wall time with its imports, and per draw the wall and process time, the verdict, reason and matched
travel, whether the time limit was reached (a result, not a failure), and whether it differs from the reference
(verdict, reason, or the matched travel by more than 0.1 mm). Exit 0 when every draw ran.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import platform
import sys
import time
from pathlib import Path

import numpy as np

NOISE_M = 0.02  # the runs' shared-scan range noise
RANGE_MIN_M, RANGE_MAX_M = 0.15, 12.0
DIFF_M = 1e-4


def points(ranges: np.ndarray) -> np.ndarray:
    ang = -np.pi + 2 * np.pi * np.arange(len(ranges)) / len(ranges)
    k = np.isfinite(ranges) & (ranges >= RANGE_MIN_M) & (ranges < RANGE_MAX_M - 1e-6)
    return np.column_stack((ranges[k] * np.cos(ang[k]), ranges[k] * np.sin(ang[k])))


def draw(z, seed: int):
    r0, r1 = z["p0"].astype(float), z["end"].astype(float)
    rng = np.random.default_rng(seed)
    n0 = r0 + rng.normal(0, NOISE_M, len(r0)) * np.isfinite(r0)
    n1 = r1 + rng.normal(0, NOISE_M, len(r1)) * np.isfinite(r1)
    return points(n0), points(n1), float(z["odom"])


def reference_path(fixture: Path) -> Path:
    return fixture.with_suffix(".reference.json")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("fixture", type=Path)
    ap.add_argument("--draws", type=int, default=5)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--time-limit-s", type=float, default=None)
    ap.add_argument("--block-scipy", action="store_true", help="measure as without scipy (the Jetson)")
    ap.add_argument("--block-numba", action="store_true", help="and without numba: with --block-scipy the brute force")
    ap.add_argument("--write-reference", action="store_true")
    a = ap.parse_args(argv)
    if a.block_scipy:
        sys.modules["scipy"] = None  # every scipy import raises ImportError
    if a.block_numba:
        sys.modules["numba"] = None
    # cold, as the truck's first check in a process: nothing of scipy imported or built before the first timed check
    # (Codex impl review 1 P2); the search path is read from what that check imported
    started = time.monotonic()
    from forklift_core.localization import insert_depth as d  # noqa: PLC0415

    z = np.load(a.fixture)
    limit = d.TIME_LIMIT_S if a.time_limit_s is None else float(a.time_limit_s)
    ref_path = reference_path(a.fixture)
    ref = json.loads(ref_path.read_text())["draws"] if ref_path.exists() and not a.write_reference else []
    ref_by = {r["seed"]: r for r in ref}
    rows, first = [], None
    for seed in range(a.draws):
        p0, end, odom = draw(z, seed)
        w0, c0 = time.monotonic(), time.process_time()
        m = d.measure_insertion(p0, end, odom, time_limit_s=limit)
        wall, cpu = time.monotonic() - w0, time.process_time() - c0
        if first is None:
            first = time.monotonic() - started  # the imports, the first reference and the first check
        row = {"seed": seed, "verdict": m.verdict, "reason": m.reason, "matched_m": m.matched_m,
               "highest_m": m.highest_m, "wall_s": wall, "cpu_s": cpu, "time_limited": m.reason == "time_limit"}
        r = ref_by.get(seed)
        if row["time_limited"] or r is None:
            row["differs"] = None
        else:
            row["differs"] = bool(r["verdict"] != m.verdict or r["reason"] != m.reason or (
                (r["matched_m"] is None) != (m.matched_m is None)) or (
                m.matched_m is not None and abs(r["matched_m"] - m.matched_m) > DIFF_M))
        rows.append(row)
        print(f"seed {seed}: {m.verdict} {m.reason} matched {m.matched_m} wall {wall:.3f} s cpu {cpu:.3f} s"
              + (" DIFFERS from the reference" if row["differs"] else ""))
    search = d.search_name()
    scipy_info = {"version": None, "error": None}
    try:
        import scipy  # noqa: PLC0415 -- after the draws: recorded, not warmed
        scipy_info["version"] = scipy.__version__
    except ImportError as e:
        scipy_info["error"] = str(e)
    out = {"fixture": str(a.fixture), "fixture_sha256": hashlib.sha256(a.fixture.read_bytes()).hexdigest(),
           "machine": platform.machine(), "python": platform.python_version(), "numpy": np.__version__,
           "scipy": scipy_info, "search": search, "time_limit_s": limit, "first_call_wall_s": first, "draws": rows}
    print(f"search {search}, scipy {scipy_info['version'] or scipy_info['error']}, first call {first:.3f} s")
    if a.write_reference:
        ref_path.write_text(json.dumps({"made_on": {k: out[k] for k in ("machine", "python", "numpy", "scipy",
                                                                          "search")},
                                        "draws": [{k: r[k] for k in ("seed", "verdict", "reason", "matched_m")}
                                                  for r in rows]}, indent=1) + "\n")
    if a.json is not None:
        a.json.write_text(json.dumps(out, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
