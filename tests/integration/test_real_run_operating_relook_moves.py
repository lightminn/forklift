"""C's relook on the operating run, the moves driven on the MCU model (plan 2026-12-21 stage 5: "read within two
moves"; docs/design/2026-12-22-c-relook-mission-path.md)."""

import json
from collections import Counter

import pytest

pytest.importorskip("websockets")

from relook_hil import PID, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401


def test_a_c_too_near_to_read_backs_twice_by_itself_reads_and_registers(mcu_model, tmp_path):
    """The lens reads the pallet from 1.00 m out only. From B's stand (about 0.85 m) the loop looks once more, shows its
    move, backs 0.10 m (a distance rule refuses forward), looks, backs 0.10 m more, reads; the person registers that C.
    Nobody asks for anything between the first C and the registration."""
    with relooking(mcu_model, tmp_path, c_read_min_m=1.00) as r:
        r.b_driven()
        r.look()
        end = r.ended()
        rows = r.relook_rows()
        print("RELOOK", json.dumps(rows))
        print("READS", json.dumps(r.reads()))
        assert end["state"] == "read" and end["moves"] == 2, rows
        submitted, moved = ([x for x in rows if x["state"] == k] for k in ("submitted", "moved"))
        assert [x["step_m"] for x in submitted] == [pytest.approx(-0.10), pytest.approx(-0.10)], rows
        c_reads = r.reads()
        assert [x["seen"] for x in c_reads] == [False, False, False, True], c_reads
        # what the board drove, by its own encoder counts: back, the asked distance, both times
        gone = [b["lens_to_face_m"] - a["lens_to_face_m"] for a, b in zip(c_reads[1:], c_reads[2:], strict=False)]
        print("MOVED", gone, "START_LENS", c_reads[0]["lens_to_face_m"])
        assert gone == [pytest.approx(0.10, abs=0.04), pytest.approx(0.10, abs=0.04)]
        # the drives the board took meanwhile: backward only, each passed by the transmit gate
        since, until = (int(c_reads[k]["ns"]) for k in (1, 3))
        drives = [q for q in r.rows("frame_queued")
                  if q.get("purpose") == "drive" and q.get("speed_mps") and since <= q["decided_ns"] <= until]
        speeds = [q["speed_mps"] for q in drives if not q.get("wheel_start")]
        starts = [q["speed_mps"] for q in drives if q.get("wheel_start")]  # at B's stand 0.06, farther back up to 0.09
        gates = Counter(g["verdict"] for g in r.rows("gate") if since <= g["ns"] <= until)
        print("BACK", len(speeds), min(speeds), max(speeds), dict(gates),
              Counter(str(t.get("reason")) for t in r.rows("tick") if since <= t["ns"] <= until))
        assert speeds and max(speeds) < 0 and min(speeds) >= -0.06 - 1e-9, speeds
        assert max(starts, default=-0.09) < 0 and min(starts, default=-0.09) >= -0.09 - 1e-9, starts
        # the wait before the first drive; a frame late in its own cycle: no byte went out, the next cycle's went
        assert gates["pass"] and set(gates) <= {"pass", "first_drive_wait:drop", "write_late:wait"}, gates
        said = [g["verdict"] for g in r.rows("gate") if since <= g["ns"] <= until]
        late = [k for k, v in enumerate(said) if v == "write_late:wait"]
        assert all("pass" in said[k + 1:k + 3] for k in late), said  # the next frame, or the one after it
        got = r.observed("C")
        (c,) = [x for x in got["candidates"] if x["stage"] == "C"]
        assert c["registrable"], c
        reg = r.asked("pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
        assert reg["stage"] == "C"
        assert len(moved) == 2
