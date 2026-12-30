"""C read from near on the operating run, the move driven on the MCU model (docs/plans/2026-12-23-c-near-read.md): the
camera is sure of the pallet inside ``SURE_M`` only, as the truck's is, and B's stand is farther out."""

import json
from collections import Counter

import pytest

pytest.importorskip("websockets")

from relook_hil import PID, SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401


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
        assert min(speeds) > 0 and max(speeds) <= 0.15 + 1e-9, speeds  # NEAR_STEP_MPS (lead 2026-12-30)
        assert not [w for w in reasons if "b_sweep_bound" in w], reasons
        # the wait before the first drive; a frame late in its own cycle: no byte went out, the next cycle's went
        assert gates["pass"] and set(gates) <= {"pass", "first_drive_wait:drop", "write_late:wait"}, gates
        said = [g["verdict"] for g in r.rows("gate") if since <= g["ns"] <= until]
        late = [k for k, v in enumerate(said) if v == "write_late:wait"]
        assert all("pass" in said[k + 1:k + 3] for k in late), said  # the next frame, or the one after it
        assert _registered(r)["confidence"] == "high"


@pytest.mark.parametrize("b_off_m", [(0.0, 0.0), (0.12, 0.12)], ids=["read_right", "read_12_cm_off"])
def test_a_pallet_never_read_ends_with_the_person_and_nothing_nearer_than_the_lens_place(mcu_model, tmp_path, b_off_m):
    """Nothing in any frame: forward to the lens' place by B's read, looked at again, then the person. B's read 12 cm off
    both ways, the pallet nearer than read (lead 2026-12-25): that much nearer and no more, the tips well off its face. The way
    to that one changes gear and may be 5.6 cm off there (2026-12-28; on the main of 2026-12-29 it was not): the mission ends then,
    and started by hand it waits for the operator's second press. One press goes on by itself
    (``test_one_start_takes_a_pallet_placed_a_little_off[read_12_cm_off]``)."""
    with relooking(mcu_model, tmp_path, c_sure_m=0.0, b_off_m=b_off_m) as r:
        r.b_driven(stops="cusp_off_tolerance" if any(b_off_m) else None)
        r.look()
        end = r.ended()
        rows, reads = r.relook_rows(), r.reads()
        print("RELOOK", json.dumps(rows))
        print("READS", json.dumps(reads))
        assert end["state"] == "person" and end["why"] in ("hull_too_close", "tip_too_close", "relook_spent"), rows
        nearest = min(x["lens_to_face_m"] for x in reads)
        assert nearest == pytest.approx(0.68 - b_off_m[0], abs=0.03), reads
        assert nearest - 0.374 > 0.15, reads  # the tips before the face: 0.31 m, and 0.19 m by the wrong read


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
