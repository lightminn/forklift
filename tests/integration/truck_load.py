"""TEST ONLY: the truck computer's load on this host, in the operating run's own process (2026-12-28, the first operating
runs: the control thread's CPU 17.8 ms in a 40 ms interval, a map 131 ms, the process a whole core of 44 ms).

Every Python call in the control thread (and the record's writer) is made dearer by ``call_us``; a map takes ``layer_ms`` of
CPU, wherever it is drawn: ``layer_compute`` goes to the layer's worker by name, so a worker in another process has it too.
``FK_PROFILE``: a file the control thread's cProfile goes to instead of the dearer calls."""

from __future__ import annotations

import atexit
import json
import os
import sys
import threading
import time

LAYER_MS = "FK_TRUCK_LAYER_MS"
LOAD = ("tick_slow", "tick_late", "write_late", "wait:", "hold:scan_stale")  # stands of a computer too slow: the run's own ticks, the maps, the poses
PLANNED = ("backoff_steer_stop", "c_transition_stand")  # the path's own stands: the wheels turned at a change of gear, the insert's


def _burn(until_s: float) -> None:
    while time.thread_time() < until_s:
        for _ in range(200):
            pass


def layer_compute(job):
    from forklift_core.live import real_layer

    t0 = time.thread_time()
    out = getattr(real_layer, "_real_compute", real_layer._compute)(job)  # noqa: SLF001
    _burn(t0 + float(os.environ.get(LAYER_MS, "0")) / 1e3)
    return out


def _hook(call_us: float):
    n = 20000
    t = time.perf_counter()
    for _ in range(n):
        pass
    turns = range(max(1, int(call_us * n / ((time.perf_counter() - t) * 1e6))))

    def hook(_frame, event, _arg):
        if event == "call" or event == "c_call":
            for _ in turns:
                pass

    return hook


def _walled(y_m: float) -> None:
    """The registered map the LiDAR's silence is asked of (``MapView`` alone) with a wall along the left, ``y_m`` off the
    start: the HIL's own map is empty, the truck's had something in the sectors that never answered."""
    import numpy as np

    from forklift_core.live import map_view
    from forklift_core.planning.grid_collision import OccupancyGrid

    init = map_view.MapView.__init__
    occ = np.zeros((600, 300), bool)
    occ[:, int((y_m + 7.5) / 0.05):int((y_m + 7.5) / 0.05) + 3] = True

    def init_(self, _occupancy, *a, **k):
        init(self, OccupancyGrid(-10.0, -7.5, 0.05, occ), *a, **k)

    map_view.MapView.__init__ = init_


def install(*, call_us: float = 0.0, layer_ms: float = 0.0, wall_y_m: float | None = None) -> None:
    from forklift_core.live import real_layer, real_run

    if wall_y_m is not None:
        _walled(wall_y_m)

    os.environ[LAYER_MS] = str(layer_ms)
    if layer_ms > 0:
        real_layer._real_compute, real_layer._compute = real_layer._compute, layer_compute  # noqa: SLF001
    run = real_run.RealRun.run
    path = os.environ.get("FK_PROFILE")

    def run_(self, *a, **k):
        if path:
            import cProfile

            p = cProfile.Profile()
            atexit.register(lambda: p.dump_stats(path))
            p.enable()
            try:
                return run(self, *a, **k)
            finally:
                p.disable()
        if call_us > 0:
            hook = _hook(call_us)
            for th in threading.enumerate():
                if th.name == "real-run-record":  # it started before: its own calls are counted from its next row
                    from forklift_core.live.real_run import RunRecord

                    write = RunRecord._write_row  # noqa: SLF001

                    def write_(rec, row):
                        sys.setprofile(hook)
                        return write(rec, row)

                    RunRecord._write_row = write_  # noqa: SLF001
            sys.setprofile(hook)
        try:
            return run(self, *a, **k)
        finally:
            sys.setprofile(None)

    real_run.RealRun.run = run_


def told(rows) -> dict:
    """What the run's record says of the load and of the standing: the share of the driving ticks that sent the wait's zero
    for anything but a planned stand (``stood_share``), for the computer's slowness alone (``load_share``), and the numbers the truck's own record is read
    by."""
    import collections

    import numpy as np

    ticks = [r for r in rows if r.get("t") == "tick" and r.get("permit") == "DRIVING"]
    pct = lambda v: [round(float(x), 1) for x in np.percentile(v, (50, 90, 100))] if len(v) else None  # noqa: E731
    gaps = [r for r in rows if r.get("t") == "pause" and r.get("kind") == "loop_gap"]
    stood = collections.Counter(str(r["reason"]) for r in ticks if r["branch"] == "wait" and r["reason"] not in PLANNED)
    off = [r["elapsed_s"] * 1e3 for r in rows if r.get("t") == "tick" and r.get("permit") == "OFF" and r["elapsed_s"]]
    out = {"driving": len(ticks), "off_elapsed_ms": pct(off), "interval_ms": pct([r["interval_s"] * 1e3 for r in ticks if r["interval_s"]]),
           "elapsed_ms": pct([r["elapsed_s"] * 1e3 for r in ticks if r["elapsed_s"]]),
           "late_starts": sum(r["interval_s"] > 0.03 for r in ticks if r["interval_s"]),
           "gap_cpu_ms": pct([r["cpu_ms"] for r in gaps if r.get("cpu_ms")]),
           "gap_process_ms": pct([r["process_cpu_ms"] for r in gaps if r.get("process_cpu_ms")]),
           "layer_ms": pct([r["ms"] for r in rows if r.get("t") == "layer_compute"]),
           "stood": dict(stood),
           "load_share": round(sum(n for w, n in stood.items() if w.startswith(LOAD)) / max(1, len(ticks)), 3),
           "stood_share": round(sum(stood.values()) / max(1, len(ticks)), 3),
           "reasons": collections.Counter(str(r["reason"]) for r in ticks).most_common(12)}
    print("TRUCK_LOAD", json.dumps(out))
    return out
