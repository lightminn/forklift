"""A pallet from the floor onto a 10 cm stand and home, then that pallet back to the floor and home, in one operating
run (docs/plans/2026-12-17-raised-drop.md 4, 6). Judged on the model board's own fork height: at the stand's height
from the put-down until the forks are out, on the floor before the way home. The LiDAR of this run sees neither the
pallet nor the stand. CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import contextlib
import signal
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rt_evidence  # noqa: E402
from test_real_run_hil import axis_rows, mcu_model  # noqa: E402,F401 -- the module's fixture
from test_real_run_operating import (  # noqa: E402
    FULL_S, LIFT_COUNTED, LIFT_STALL_PROOF, PALLET, OperatingConsole, Site, _approved_inside_free, _board_lift_identity,
    _closed_record, _events, _explain, _ready_to_submit, operating, self_answers)
from test_real_run_operating_next_pallet import carry  # noqa: E402

DROP_M = 0.10
# the stand straight ahead of the pallet: no cusp on the way to either pick (ws1 job 30116: the second pick's approach to
# the S10-A's drop at (4.0, -1.5, -90 deg) stopped on a cusp off tolerance), and no turn over the stand, which the body
# cannot pass (raised drop 5)
STAND = [4.6, 0.0, 0.0]


def carries(rec) -> None:
    """C11: the lift held with its encoder read beside the tape, higher than this job's carry."""
    rec["items"]["lift"]["hold"].append({"raised_cm": 24.0, "sag_cm_after_60s": 0.2, "state_lift_m": 0.24})


def true_heights(rows, axis) -> list:
    """Per mission, the forks' true height above their start in every stage (each tick's board row)."""
    out, i, floor = [{}], 0, axis[0][3]
    for r in rows:
        if r.get("t") == "mission_result":
            out.append({})
        elif r.get("t") == "tick" and r.get("phase"):
            while i + 1 < len(axis) and axis[i + 1][7] <= r["ns"]:
                i += 1
            out[-1].setdefault(r["phase"], []).append(axis[i][3] - floor)
    return out


def test_a_pallet_goes_onto_a_stand_and_back_to_the_floor(mcu_model, tmp_path):
    site = Site(tmp_path / "site", cfg_over=_approved_inside_free(_board_lift_identity(mcu_model)), record_over=carries)
    state = tmp_path / "state"
    _closed_record(state)
    with operating(mcu_model, tmp_path, site, duration_s=2 * FULL_S, extra_argv=("--full-transport",),
                   recovery_state=state, raised_drop=True,
                   model_args=(*LIFT_COUNTED, *LIFT_STALL_PROOF)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        answered, seen = [], set()
        try:
            reg = _ready_to_submit(c)
            r = c.ask("place", item="drop", id="D-S10", pose=STAND, surface_m=DROP_M, support_m=[0.6, 0.4])
            assert r["t"] == "ack", r
            carry(run, c, {**reg, "targets_revision": r["targets_revision"]}, 1, answered, seen)
            time.sleep(2.0)
            r = c.ask("rearm")
            assert r["t"] == "ack", r
            c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == r["control_gen"], 5)
            (put,), (stand,) = (c.status["placement"][k] for k in ("put_down", "stands"))
            assert put["surface_m"] == stand["surface_m"] == DROP_M, (put, stand)
            assert c.ask("place", item="drop", id="D-S10", pose=PALLET, surface_m=0.0)["t"] == "ack"
            r = c.ask("pallet_register", pallet_id="P-S10", pose=put["pose"])  # its height: the stand's, not asked for
            assert r["t"] == "ack", r
            carry(run, c, r, 1, answered, seen)  # the same pallet: one is down
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
            run.model.terminate()  # its axis log flushed and closed: the close's kill would cut the last line (ws1 30118)
            assert run.model.wait(10) == 0, "the model's axis log was not written whole"
        finally:
            with contextlib.suppress(Exception):
                c.close()
            if run.proc.poll() is None:
                run.bridge.closing()
                run.finish(signal.SIGINT, timeout=60)
            said = (_events(run.rows(), "end") or [{"reason": "no end row"}])[-1]
            whole = [r["reason"] for r in said.get("results") or []] == ["complete", "complete"]
            rt_evidence.run_end("operating_raised_drop", {**said, "reason": "mission_done"} if whole else said,
                                run.rows(), run.out)
    end = _events(run.rows(), "end")[-1]
    assert [e["reason"] for e in end["results"]] == ["complete", "complete"], end["results"]
    assert not answered and [k for k, _ in self_answers(run.rows())] == ["lifted", "settled", "withdrawn"] * 2, answered
    assert code == 0, end
    up, down = true_heights(run.rows(), axis_rows(run.axis_log))[:2]
    span = {k: {p: (round(min(v), 4), round(max(v), 4)) for p, v in h.items()} for k, h in (("up", up), ("down", down))}
    print(span)
    assert min(up["transport"]) > DROP_M + 0.05 and min(up["lower"]) > DROP_M - 0.01, span
    assert all(abs(h - DROP_M) < 0.01 for h in up["withdraw"]), span  # held there until the forks are out
    assert abs(up["settle"][0] - DROP_M) < 0.01 and up["settle"][-1] < 0.012, span
    assert max(up["return_home"]) < 0.012 and max(down["return_home"]) < 0.012, span
    assert all(abs(h - DROP_M) < 0.01 for h in down["insert"]) and min(down["transport"]) > DROP_M + 0.05, span
    assert max(down["withdraw"]) < 0.012, span
