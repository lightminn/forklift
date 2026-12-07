#!/usr/bin/env python3
"""Read-speed plan (docs/plans/2026-12-07-read-frame-speed.md 5) on the Jetson: the window reads before and after.

Run from the root of the tree being measured (``PYTHONPATH=src:.``); the same script serves the old tree (before
the change, ``serial`` only) and the new one (``serial`` and ``pool``):

  serial   every frame read one after another in this process, as the worker thread did (per-frame and window time)
  pool     the same windows through ``forklift_core.live.read_pool.ReadPool`` (new tree only; start time included)
  compare  two output folders: the same reads, read by read, pickle byte for byte

Windows: the B captures' first ``--b-frames`` frames read at stage B, the C captures' first ``--c-frames`` at stage C
(``b_openings_through=False``, the handoff these captures give), as the real feed's B 10 and C 15 windows.

  PYTHONPATH=src:. python jetson_bench.py serial --cap CAP --out OUT/old
  PYTHONPATH=src:. python jetson_bench.py pool   --cap CAP --out OUT/pool
  PYTHONPATH=src:. python jetson_bench.py compare OUT/old OUT/new   # from the new tree: unpickling imports it

Load on the control loop (2026-12-07 Jetson run: the teleop loop overran during the serial runs only):

  --blas-threads N  OpenBLAS / OpenMP threads of this process (set before numpy loads; unset = the library's default,
                    every core on the Jetson's OpenBLAS)
  --probe-hz HZ     a thread in this process waking at HZ for the whole timed part, as the real run's control loop
                    beside the recognition worker: wake-to-wake gaps over 2 periods, the largest, the most in one
                    second (sliding), the autonomy loop's stop shapes (3 consecutive over 30 ms, one over 60 ms), and when
                    (``probe`` in bench.json). It separates causes; the pass is judged on the real loop's record. The serial run's probe stands for the reads in the
                    control process itself (the pool's fallback, or the code before the pool).

bench.json carries ``wall_start`` / ``wall_end`` (epoch s) of the timed part, for ``teleop_gaps.py``.
"""
import argparse
import json
import os
import pickle
import statistics
import sys
import time
from pathlib import Path


def _windows(cap: Path, b_frames: int, c_frames: int):
    import yaml

    from forklift_core.perception.bundled_recognition import load_recognition_config
    from tools import bundled_pallet_model as model
    from tools import recognition_rejudge as R
    from tools.bundled_spec import build

    spec = build(yaml.safe_load(model.DEFAULT_MEASUREMENTS.read_text()))
    params = load_recognition_config(R.REPO / "config/real/recognition_bundled.yaml")["params"]
    out = []
    for d in sorted(p.parent for p in cap.glob("*/capture.json")):
        meta = R.without_truth(json.loads((d / "capture.json").read_text()))
        stage = "C" if "_C_" in d.name else "B"
        n = c_frames if stage == "C" else b_frames
        scenes = R._scenes(d, meta, None)[:n]  # noqa: SLF001
        out.append((d.name, stage, False if stage == "C" else None, scenes))
    return spec, params, out


def _env():
    import numpy as np

    return {"cpus": os.cpu_count(), "numpy": np.__version__, "python": sys.version.split()[0],
            "blas_env": {k: os.environ.get(k) for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS")}}


class Probe:
    """Wake-to-wake gaps of a thread waking at ``hz`` on absolute deadlines (a late wake does not shift the next)."""

    def __init__(self, hz: float):
        import threading

        self.period = 1.0 / float(hz)
        self.stop = threading.Event()
        self.started = threading.Event()
        self.gaps: list = []  # (wall time, gap s)
        self.thread = threading.Thread(target=self._run, name="probe", daemon=True)

    def _run(self) -> None:
        last = nxt = time.monotonic()  # the first wake is measured against this reference
        self.started.set()
        while True:
            nxt += self.period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()  # missed: restart the schedule from now
            if self.stop.is_set():  # a wake after the timed part ended is not counted
                return
            now = time.monotonic()
            self.gaps.append((time.time(), now - last))
            last = now

    def __enter__(self):
        self.thread.start()
        if not self.started.wait(5):  # the load starts only once the reference is taken
            raise RuntimeError("probe thread did not start")
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(5)

    def summary(self) -> dict:
        """Over 2 periods, the most of those in any sliding 1 s (the teleop check: 3 over 40 ms in 1 s), and the
        autonomy loop's stop shapes (3 consecutive over 30 ms, one over 60 ms)."""
        limit = 2 * self.period
        over = [(t, g) for t, g in self.gaps if g > limit]
        best = lo = 0
        for hi, (t, _) in enumerate(over):
            while t - over[lo][0] > 1.0:
                lo += 1
            best = max(best, hi - lo + 1)
        runs3 = run = 0
        for _, g in self.gaps:
            run = run + 1 if g > 0.030 else 0
            runs3 += run == 3
        return {"hz": round(1 / self.period, 3), "cycles": len(self.gaps), "limit_ms": limit * 1e3,
                "over": len(over), "max_ms": max((g for _, g in self.gaps), default=0.0) * 1e3,
                "max_per_s": best, "runs3_over30": runs3, "over60": sum(g > 0.060 for _, g in self.gaps),
                "over_at": [(round(t, 3), round(g * 1e3, 1)) for t, g in over[:50]]}


class _NoProbe:
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return None

    def summary(self):
        return None


def _probe(a):
    return Probe(a.probe_hz) if a.probe_hz else _NoProbe()


def serial(a) -> dict:
    from forklift_core.perception import bundled_decision as bd

    spec, params, windows = _windows(a.cap, a.b_frames, a.c_frames)
    rows, reads = [], {}
    for name, stage, through, scenes in windows:  # warm-up outside the timed part
        bd.read_frame(scenes[0], spec, stage=stage, params=params, b_openings_through=through)
    with _probe(a) as probe:  # the reads' own start and end, inside the probe
        wall_start = time.time()
        _serial_windows(bd, spec, params, windows, rows, reads)
        wall_end = time.time()
    return {"mode": "serial", "env": _env(), "wall_start": wall_start, "wall_end": wall_end,
            "probe": probe.summary(), "windows": rows}, reads


def _serial_windows(bd, spec, params, windows, rows, reads) -> None:
    for name, stage, through, scenes in windows:
        ts = []
        t0 = time.perf_counter()
        for i, s in enumerate(scenes):
            t = time.perf_counter()
            reads[(name, i)] = bd.read_frame(s, spec, stage=stage, params=params, b_openings_through=through)
            ts.append(time.perf_counter() - t)
        rows.append({"capture": name, "stage": stage, "frames": len(scenes), "window_s": time.perf_counter() - t0,
                     "frame_median_s": statistics.median(ts), "frame_max_s": max(ts)})


def pool(a) -> dict:
    from forklift_core.live import read_pool as rp

    spec, params, windows = _windows(a.cap, a.b_frames, a.c_frames)
    t0 = time.perf_counter()
    p = rp.ReadPool(workers=a.workers, **({} if a.nice is None else {"nice": a.nice})).start()
    while p.state == "starting":
        time.sleep(0.05)
    start_s = time.perf_counter() - t0
    if p.state != "ready":
        raise SystemExit(f"pool {p.state}: {p.reason}")
    rows, reads = [], {}
    try:
        with _probe(a) as probe:  # the reads' own start and end, inside the probe
            wall_start = time.time()
            for name, stage, through, scenes in windows:
                t = time.perf_counter()
                got = p.read(scenes, spec, stage, params, through)
                rows.append({"capture": name, "stage": stage, "frames": len(scenes),
                             "window_s": time.perf_counter() - t})
                for i, r in enumerate(got):
                    reads[(name, i)] = r
            wall_end = time.time()
    finally:
        p.close()
    return {"mode": "pool", "env": _env(), "start_s": start_s, "reports": p.reports, "wall_start": wall_start,
            "wall_end": wall_end, "probe": probe.summary(), "windows": rows}, reads


def compare(a) -> int:
    x = pickle.loads((a.a / "reads.pkl").read_bytes())
    y = pickle.loads((a.b / "reads.pkl").read_bytes())
    if x.keys() != y.keys():
        print(f"different frames: {sorted(x.keys() ^ y.keys())[:5]}")
        return 1
    diff = [k for k in x if pickle.dumps(x[k]) != pickle.dumps(y[k])]  # read by read: no sharing across reads
    print(f"{a.a} vs {a.b}: {len(x)} reads, {len(diff)} differ {diff[:5]}")
    return 1 if diff else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for cmd in ("serial", "pool"):
        s = sub.add_parser(cmd)
        s.add_argument("--cap", type=Path, required=True, help="a capture folder: <name>/capture.json + frames")
        s.add_argument("--out", type=Path, required=True)
        s.add_argument("--b-frames", type=int, default=10)
        s.add_argument("--c-frames", type=int, default=15)
        s.add_argument("--blas-threads", type=int, default=None)
        s.add_argument("--probe-hz", type=float, default=0.0)
        if cmd == "pool":
            s.add_argument("--workers", type=int, default=3)
            s.add_argument("--nice", type=int, default=None, help="default read_pool.NICE")
    c = sub.add_parser("compare")
    c.add_argument("a", type=Path)
    c.add_argument("b", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "compare":
        return compare(a)
    if a.blas_threads is not None:  # before numpy loads (nothing above imports it)
        for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
            os.environ[k] = str(a.blas_threads)
    result, reads = (serial if a.cmd == "serial" else pool)(a)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "reads.pkl").write_bytes(pickle.dumps(reads))
    (a.out / "bench.json").write_text(json.dumps(result, indent=1, default=str))
    for r in result["windows"]:
        extra = f" frame median {r['frame_median_s']:.2f} s" if "frame_median_s" in r else ""
        print(f"{a.cmd:6} {r['capture']:<22} {r['stage']} {r['frames']:>2} frames: window {r['window_s']:.1f} s{extra}")
    if a.cmd == "pool":
        print(f"pool start {result['start_s']:.1f} s, children {[(r['pid'], r['nice']) for r in result['reports']]}")
    if result.get("probe"):
        pr = result["probe"]
        print(f"probe {pr['hz']} Hz: {pr['cycles']} cycles, over {pr['limit_ms']:.0f} ms {pr['over']}, "
              f"max {pr['max_ms']:.1f} ms, most in 1 s {pr['max_per_s']}, 3x>30 ms {pr['runs3_over30']}, "
              f">60 ms {pr['over60']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
