"""C read from near on the operating run, the move driven on the MCU model (docs/plans/2026-12-23-c-near-read.md): the
camera is sure of the pallet inside 0.70 m only, as the truck's was on 2026-12-23, and B's stand is farther out."""

import json
from collections import Counter

import pytest

pytest.importorskip("websockets")

from relook_hil import PID, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

SURE_M = 0.70


def _registered(r):
    (c,) = [x for x in r.observed("C")["candidates"] if x["stage"] == "C"]
    assert c["registrable"], c
    assert r.asked("pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])["stage"] == "C"
    return c


def test_a_c_read_in_few_frames_goes_near_by_itself_reads_for_sure_and_registers(mcu_model, tmp_path):
    """3 of 15 frames at B's stand: the loop shows its move, drives forward to where the camera is sure, looks again and
    reads; the person registers that C. Nobody asks for anything between the first C and the registration."""
    with relooking(mcu_model, tmp_path, c_sure_m=SURE_M, c_far_frames=3) as r:
        r.b_driven()
        r.look()
        end = r.ended()
        rows, reads = r.relook_rows(), r.reads()
        print("RELOOK", json.dumps(rows))
        print("READS", json.dumps(reads))
        assert end["state"] == "read" and end["moves"] in (1, 2) and end.get("unsure") is None, rows
        assert reads[0]["lens_to_face_m"] > SURE_M and reads[0]["seen"] == 3, reads
        assert reads[-1]["lens_to_face_m"] <= SURE_M and reads[-1]["seen"] == reads[-1]["n"], reads
        steps = [x["step_m"] for x in rows if x["state"] == "submitted"]
        assert steps and min(steps) > 0.0, rows
        # what the board drove, by its own encoder counts: forward, the asked distance
        gone = reads[0]["lens_to_face_m"] - reads[-1]["lens_to_face_m"]
        print("MOVED", gone, "ASKED", steps, "START_LENS", reads[0]["lens_to_face_m"])
        assert gone == pytest.approx(sum(steps), abs=0.04)
        since, until = int(reads[0]["ns"]), int(reads[-1]["ns"])
        speeds = [q["speed_mps"] for q in r.rows("frame_queued") if q.get("purpose") == "drive" and q.get("speed_mps")
                  and since <= q["decided_ns"] <= until]
        gates = Counter(g["verdict"] for g in r.rows("gate") if since <= g["ns"] <= until)
        reasons = Counter(str(t.get("reason")) for t in r.rows("tick") if since <= t["ns"] <= until)
        print("FORWARD", len(speeds), min(speeds), max(speeds), dict(gates), reasons)
        assert min(speeds) > 0 and max(speeds) <= 0.12 + 1e-9, speeds
        assert not [w for w in reasons if "b_sweep_bound" in w], reasons
        # the wait before the first drive; a frame late in its own cycle: no byte went out, the next cycle's went
        assert gates["pass"] and set(gates) <= {"pass", "first_drive_wait:drop", "write_late:wait"}, gates
        said = [g["verdict"] for g in r.rows("gate") if since <= g["ns"] <= until]
        late = [k for k, v in enumerate(said) if v == "write_late:wait"]
        assert all("pass" in said[k + 1:k + 3] for k in late), said  # the next frame, or the one after it
        assert _registered(r)["confidence"] == "high"


def test_a_pallet_never_read_ends_with_the_person_and_nothing_past_the_range(mcu_model, tmp_path):
    """Nothing in any frame: forward as far as B's range rectangle lets it, looked at again, then the person."""
    with relooking(mcu_model, tmp_path, c_sure_m=0.0) as r:
        r.b_driven()
        r.look()
        end = r.ended()
        rows, reads = r.relook_rows(), r.reads()
        print("RELOOK", json.dumps(rows))
        print("READS", json.dumps(reads))
        assert end["state"] == "person" and end["why"] in ("hull_too_close", "tip_too_close", "relook_spent"), rows
        assert min(x["lens_to_face_m"] for x in reads) >= 0.68 - 0.02, reads  # the tips 0.31 m before the face


@pytest.mark.parametrize("says", ["opening_blocked", "opening_unobserved"])
def test_the_openings_seen_blocked_stop_it_and_not_seen_do_not(says, mcu_model, tmp_path):
    with relooking(mcu_model, tmp_path, c_sure_m=SURE_M, c_far_frames=3, c_says=(says,)) as r:
        r.b_driven()
        r.look()
        end = r.ended()
        print("RELOOK", json.dumps(r.relook_rows()))
        if says == "opening_blocked":
            assert end["state"] == "person" and end["why"] == "opening_blocked" and end["moves"] >= 1, end
            return
        assert end["state"] == "read" and end["unsure"] == "openings" and end["moves"] >= 1, end
        assert "openings_unseen" in _registered(r)["flags"]
