"""Two pallets in one operating run (docs/plans/2026-12-17-map-placement.md D8). A file of its own: two whole transports
are the longest realtime test, and the realtime shards are dealt by file.
CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import contextlib
import math
import signal
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rt_evidence  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401 -- the module's fixture
from test_real_run_operating import (  # noqa: E402
    FULL_S, LIFT_COUNTED, LIFT_STALL_PROOF, PALLET, OperatingConsole, Site, _approved_inside_free, _board_lift_identity,
    _closed_record, _confirm_pallet, _events, _explain, _ready_to_submit, operating)


def carry(run, c, reg, put: int, answered: list, seen: set) -> None:
    """The registered pallet confirmed, carried and put down, the operator's questions answered; ``put``: how many are
    down then. A question taken back as its answer comes in (the truck not quite still) is asked and answered again: it
    counts once in ``answered`` (ws1 29874: both transports done, one answer too many)."""
    kinds = set()
    r = _confirm_pallet(c, reg)
    assert r["t"] == "ack", r
    r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=reg["targets_revision"])
    assert r["t"] == "ack", r
    c.drove, c.mission_ran, c.ended = False, False, None  # this mission's own start (check_started)
    end_at = time.monotonic() + FULL_S
    while time.monotonic() < end_at:
        assert run.proc.poll() is None, _explain(run)
        c.check_started()
        s = c.status
        op = s.get("operator_request")
        if op is not None and op["serial"] not in seen:
            seen.add(op["serial"])
            a = c.ask("operator_answer", kind=op["kind"], serial=op["serial"],
                      verdict=rt_evidence.looked_at(run.axis_log, op))
            if a["t"] == "ack" and op["kind"] not in kinds:
                kinds.add(op["kind"])
                answered.append(op["kind"])
        if s["permit"]["state"] == "LATCHED" and s["mission"]["status"] == "idle":
            break
        time.sleep(0.05)
    s = c.wait(lambda s: s["permit"]["start_rearms"], 5)
    assert len(s["placement"]["put_down"]) == put and s["mission"]["end_reason"] == "complete", s["mission"]


def test_the_next_pallet_goes_in_the_same_operating_run(mcu_model, tmp_path):
    """Map placement D8: after a completed transport the run stays; its end is released by a rearm, the next pallet is
    placed, confirmed and carried, and the operator's SIGINT then ends a done run. What both put down is kept."""
    site = Site(tmp_path / "site", cfg_over=_approved_inside_free(_board_lift_identity(mcu_model)))
    state = tmp_path / "state"
    _closed_record(state)
    with operating(mcu_model, tmp_path, site, duration_s=2 * FULL_S, extra_argv=("--full-transport",),
                   recovery_state=state, model_args=(*LIFT_COUNTED, *LIFT_STALL_PROOF)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        answered, seen = [], set()

        try:
            carry(run, c, _ready_to_submit(c), 1, answered, seen)
            time.sleep(2.0)  # past the insert record's close: the run is still there
            assert run.proc.poll() is None, _explain(run)
            r = c.ask("rearm")
            assert r["t"] == "ack", r
            c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == r["control_gen"], 5)
            drop = c.status["placement"]["drop"]["pose"]
            # beside the first one: 0.8 m behind it (0.2 m between them) the planner has no way past it, in 300 s neither
            assert c.ask("place", item="drop", id="D-S10", pose=[drop[0] - 0.8, drop[1], drop[2]])["t"] == "ack"
            # straight ahead of where the truck stands now; one kept at PALLET, for which the truck backs up first, is
            # test_real_run_operating_next_pallet_reverse.py's
            x, y, yaw = (c.status["map"]["pose"][k] for k in ("x_m", "y_m", "yaw_rad"))
            r = c.ask("pallet_register", pallet_id="P-S10",
                      pose=[x + PALLET[0] * math.cos(yaw), y + PALLET[0] * math.sin(yaw), yaw])
            assert r["t"] == "ack", r
            carry(run, c, r, 2, answered, seen)
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            if run.proc.poll() is None:
                run.bridge.closing()
                run.finish(signal.SIGINT, timeout=60)
            said = (_events(run.rows(), "end") or [{"reason": "no end row"}])[-1]
            whole = [r["reason"] for r in said.get("results") or []] == ["complete", "complete"]
            rt_evidence.run_end("operating_next_pallet", {**said, "reason": "mission_done"} if whole else said,
                                run.rows(), run.out)  # a run that stopped short keeps its record, however it failed
    end = _events(run.rows(), "end")[-1]
    assert [e["reason"] for e in end["results"]] == ["complete", "complete"], end["results"]
    assert [r["reason"] for r in _events(run.rows(), "mission_result")] == ["complete", "complete"]
    assert answered == ["lifted", "settled", "withdrawn"] * 2
    assert code == 0 and end["reason"] == "signal" and end["verdict"] == "done", end
    assert end["insert_record"]["state"] == "closed", end
