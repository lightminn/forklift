"""The board's cycle late just after the truck has stopped in front of the pallet (UBAI, 2026-12-27: the place was given up
and the truck stood for 19 min with nobody told): one press still takes the pallet all the way."""

import json
import signal
import threading
import time

import pytest

pytest.importorskip("websockets")

from relook_hil import relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401
from test_real_run_operating_one_press import SURE_M, WHOLE_S  # noqa: E402

from forklift_core.mcu_link.messages import FaultFlag  # noqa: E402


def _late_after_the_stop(r, after_s, told):
    """The board model held for 60 ms (its limit is 49), ``after_s`` after the page is told of the approach's end."""
    end = time.monotonic() + WHOLE_S
    while time.monotonic() < end:
        permit = (r.c.status or {}).get("permit") or {}
        if permit.get("state") == "LATCHED" and permit.get("reason") == "mission_end:approach_only_done":
            time.sleep(after_s)
            r.run.model.send_signal(signal.SIGSTOP)
            time.sleep(0.060)
            r.run.model.send_signal(signal.SIGCONT)
            told.append(time.monotonic())
            return
        time.sleep(0.002)


@pytest.mark.parametrize("after_s", [0.05, 0.1, 0.2])  # the board has let go by then
def test_a_board_late_as_the_truck_comes_to_rest_ends_nothing(mcu_model, tmp_path, after_s):  # noqa: F811
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=3, duration_s=WHOLE_S,
                   placed=(0.0, 0.0, 0.0)) as r:
        told = []
        threading.Thread(target=_late_after_the_stop, args=(r, after_s, told), daemon=True).start()
        end, took = r.one_press(WHOLE_S)
        done = next(e for e in r.rows("mission_result") if e["reason"] == "approach_only_done")
        states = r.rows("state")
        stop = next(e["ns"] for e in r.rows("permit") if e["event"] == "latched")
        gap = next((s for s in states if s["faults"] & int(FaultFlag.ENCODER_GAP) and s["rx_ns"] > stop), None)
        before = [s for s in states if gap is not None and gap["mcu_us"] - 250_000 <= s["mcu_us"] <= gap["mcu_us"]]
        stood = [e for e in r.rows("warning") if e.get("kind") == "gap_standing"]
        print("LATE_BOARD", json.dumps({
            "after_s": after_s, "reason": end["reason"], "took_s": round(took, 1), "gap_standing": len(stood),
            "after_stop_ms": None if gap is None else round((gap["rx_ns"] - stop) / 1e6),
            "rolled_in_250ms_counts": None if not before else before[-1]["wheel_l"] - before[0]["wheel_l"],
            "person": [e.get("why") for e in r.relook_rows() if e["state"] == "person"]}))
        assert done and told and gap is not None and stood
        assert end["reason"] == "complete", end
