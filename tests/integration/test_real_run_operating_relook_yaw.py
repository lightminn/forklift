"""C's relook on the operating run with B 11 degrees off (plan 2026-12-21 stage 5; the moves driven on the MCU model)."""

import json

import pytest

pytest.importorskip("websockets")

from relook_hil import PID, SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401


def test_a_b_eleven_degrees_off_is_read_from_near_and_registers_as_it_is(mcu_model, tmp_path):
    """B read the pallet 11 degrees off its true yaw, and C is sure of it inside ``SURE_M`` only: from nearer the loop's
    widened window (15 degrees about B's pallet centre) reads the pallet as it is, 11 degrees from B's -- outside the
    console's first C window (10 degrees)."""
    with relooking(mcu_model, tmp_path, b_err_deg=11.0, c_sure_m=SURE_M, c_far_frames=3) as r:
        r.b_driven()
        r.look()
        end = r.ended()
        print("RELOOK", json.dumps(r.relook_rows()))
        print("READS", json.dumps(r.reads()))
        assert end["state"] == "read" and end["moves"] in (1, 2), r.relook_rows()
        (c,) = [x for x in r.observed("C")["candidates"] if x["stage"] == "C"]
        assert c["face_map"][2] == pytest.approx(0.192, abs=0.01)  # 11 degrees: the pallet's own yaw, not B's
        assert c["registrable"], c
        assert r.asked("pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])["stage"] == "C"
