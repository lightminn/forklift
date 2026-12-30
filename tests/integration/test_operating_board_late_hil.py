"""The mock board held for a moment (SIGSTOP) while the truck drives: what a crowded node did to the scenario rounds of 2026-12-30,
on purpose (docs/plans/2026-12-30-board-late-while-driving.md). The truck stands, is placed by the LiDAR and goes on. The truck's own
board was never late (14 records, 12-28 and 12-29). Each run prints LATE."""

import json
import os
import signal
import threading
import time

import pytest

pytest.importorskip("websockets")

from forklift_core.live.real_loop import GO_STOPS  # noqa: E402
from relook_hil import relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401
from test_truck_night_hil import DECK, GYRO, WHEELS  # noqa: E402
from test_truck_scenarios_hil import ROOM, scene  # noqa: E402


@pytest.mark.slow
@pytest.mark.parametrize("again", range(2))
@pytest.mark.parametrize("ms, phase", [(45, "transport"), (60, "transport"), (110, "transport"), (150, "transport"), (400, "transport"), (1000, "transport"),
                                       (80, "approach"), (80, "insert"), (80, "return_home")])
def test_the_board_late_once_on_the_way(mcu_model, tmp_path, ms, phase, again):  # noqa: F811
    s = scene()
    with relooking(mcu_model, tmp_path, linked=True, whole=True, duration_s=900, pallet=s["pallet"], bounds=ROOM, placed=(0.0, 0.0, 0.0), gyro=GYRO,
                   deck=DECK, wheels=WHEELS) as r:
        r.picked, at = list(s["pallet"]), []

        def held():
            while not at:
                time.sleep(0.02)
                q = r.c.status or {}
                if (q.get("mission") or {}).get("phase") == phase and (q.get("permit") or {}).get("state") == "DRIVING":
                    time.sleep({"insert": 1.0, "approach": 2.0}.get(phase, 4.0) + again)
                    at.append(time.monotonic_ns())
                    os.kill(r.run.model.pid, signal.SIGSTOP)
                    time.sleep(ms / 1e3)
                    os.kill(r.run.model.pid, signal.SIGCONT)
        threading.Thread(target=held, daemon=True).start()
        end = {"reason": "not_ended"}
        try:
            end, _ = r.one_press(400, drop=list(s["drop"]), person_s=5.0, went_on=(*GO_STOPS, "blade_way_blocked", "insert_aside"))
        except AssertionError as e:
            end = {"reason": f"not_ended:{str(e)[:160]}"}
        assert at
        near, last, bits, gap = [], None, set(), 0.0
        for q in r.rows("state"):
            if at[0] - 100_000_000 <= q["rx_ns"] <= at[0] + 3_000_000_000:
                gap = max(gap, 0.0 if last is None else (q["mcu_us"] - last) / 1e3)
                bits |= {b for b in range(32) if q["faults"] >> b & 1}
            last = q["mcu_us"]
        for t in ("permit", "stop_decision", "mission_result"):
            for q in r.rows(t):
                n = q.get("ns") or q.get("written_ns")
                if n and at[0] <= n <= at[0] + 20_000_000_000:
                    near.append([round((n - at[0]) / 1e9, 3), t, q.get("event") or q.get("kind") or "", q.get("reason") or q.get("why") or ""])
        row = {"ms": ms, "phase": phase, "again": again, "took_s": end.get("took_s"), "reason": end["reason"], "gap_ms": round(gap, 1), "bits": sorted(bits), "ends": [q["reason"] for q in r.rows("mission_result")][-3:],
               "near": sorted(near)[:14]}
        print("LATE", json.dumps(row))
        with open(tmp_path / "scenario.jsonl", "a") as f:
            f.write(json.dumps(row) + "\n")
        assert end["reason"] == "complete", row
        told = r.rows("warning")  # these rows carry time_s, no ns
        assert not [q for q in told if q["kind"] == "kept_for_person"], row
        if ms >= 60:  # past the mock board's own limit (about 49 ms): it did lose a step, and the truck did stand for it
            assert [q for q in told if q["kind"] == "gap_standing" or q["kind"] == "silence_carried" and q["gap_s"] >= ms / 1e3], row
