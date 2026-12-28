"""The camera job's insertion alone, over and over: each case comes up to the pallet beside its line or turned to it, and its
wheels are held where the insertion starts and shortly before its end, so they set off faster than asked (2026-12-25: a mock
job ended there twice, each time by such a push, which one run through had not shown). Each prints one line. The last two,
which roll on past the end, always run; ``INSERT_REPEATS=1`` runs all ten (about 12 minutes)."""

import json
import os
import signal
import threading
import time

import pytest

pytest.importorskip("websockets")

from relook_hil import DEPTH, INSERT_M, pallet_centre, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

FACE_X = pallet_centre()[0] - DEPTH / 2
REAR_AT_END = FACE_X + INSERT_M - 1.29  # the rear axle where the tips are as deep as they go

# (the stand aside m, turned deg, held at the start s, the way left at the end's hold m, held there s)
# held longer than a second while still asked to roll on, the wheel watch ends the run: the long holds are at the very end
CASES = [(0.0, 0.0, 0.12, 0.020, 0.3), (0.0, 0.0, 0.24, 0.025, 0.6), (0.009, 0.0, 0.12, 0.020, 1.0),
         (-0.009, 0.0, 0.24, 0.025, 0.3), (0.0, 1.0, 0.12, 0.020, 0.6), (0.0, -1.0, 0.24, 0.025, 1.0),
         (0.006, 0.5, 0.24, 0.020, 0.6), (-0.006, -0.5, 0.12, 0.025, 1.0), (0.006, -1.0, 0.0, 0.012, 1.5),
         (-0.006, 1.0, 0.24, 0.012, 2.0)]


def _held_twice(r, start_s, left_m, end_s):
    """The model's wheels stand as the insertion begins and again with ``left_m`` to go, each for its seconds."""
    over, held = threading.Event(), []

    def hold(for_s, why):
        r.run.model.send_signal(signal.SIGUSR2)
        time.sleep(for_s)
        r.run.model.send_signal(signal.SIGUSR2)
        held.append(why)

    def watch():
        while not over.is_set():
            s = r.c.status or {}
            pose = (s.get("map") or {}).get("pose")
            if (s.get("mission") or {}).get("phase") == "insert":
                if start_s and not held:
                    hold(start_s, "start")
                elif pose is not None and REAR_AT_END - float(pose["x_m"]) <= left_m:
                    hold(end_s, "end")
                    return
            time.sleep(0.01)

    threading.Thread(target=watch, daemon=True).start()
    return over, held


@pytest.mark.parametrize(("aside_m", "turned_deg", "start_s", "left_m", "end_s"), [
    pytest.param(*case, id=f"case{i}", marks=[] if i >= 8 else pytest.mark.skipif(
        os.environ.get("INSERT_REPEATS") != "1", reason="INSERT_REPEATS=1 runs all ten")) for i, case in enumerate(CASES)])
def test_the_insertion_ends_in_the_lift(mcu_model, tmp_path, aside_m, turned_deg, start_s, left_m, end_s):
    with relooking(mcu_model, tmp_path, linked=True, duration_s=300, b_off_m=(0.0, aside_m), b_err_deg=turned_deg) as r:
        over, held = _held_twice(r, start_s, left_m, end_s)
        try:
            r.b_driven()
            end = r.c_lifted()
        finally:
            over.set()
            at = [(t["core_t"], t["odom"][0]) for t in r.rows("tick") if t.get("phase") == "insert"]
            v = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(at, at[5:])]
            off = [{k: w.get(k) for k in ("phase", "position_error_m", "yaw_error_rad", "way_left_m")}
                   for w in r.rows("warning") if w.get("kind") == "endpoint_off_tolerance"]
            print("INSERT", json.dumps({
                "aside_m": aside_m, "turned_deg": turned_deg, "held": held, "peak_mps": round(max(v, default=0.0), 3),
                "took_s": round(at[-1][0] - at[0][0], 1) if at else None, "beside_the_end": off,
                "past_mm": round(1000 * (at[-1][1] - REAR_AT_END), 1) if at else None,
                "ends": [q["reason"] for q in r.rows("mission_result")]}))
        assert end["reason"] == "s10_lifted", end
        assert "end" in held, held
