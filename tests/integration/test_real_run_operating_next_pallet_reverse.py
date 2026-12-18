"""The next pallet 15 cm beside where the first one stood, in one operating run
(docs/plans/2026-12-17-gap-correction.md). The pallet is put aside on purpose: with the planner's steering room the truck comes back to within 1 cm and 0.3 deg of
its start (ws1 29804), and a pallet straight ahead of it needs no reverse any more. Before that the return itself ended
58 mm and 3 deg (ws1 29714) or 197 mm and 9 deg (ws1 29782) off, which asked for one. That the second plan is taken is asked
from a fixed start (test_real_run_operating_bundle2.py, 25 cm before the pallet). A file of its own: the realtime shards are
dealt by file. CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_real_run_hil import mcu_model  # noqa: E402,F401 -- the module's fixture
from test_real_run_operating import (  # noqa: E402
    FULL_S, LIFT_COUNTED, LIFT_STALL_PROOF, PALLET, OperatingConsole, Site, _approved_inside_free, _board_lift_identity,
    _closed_record, _confirm_pallet, _events, _explain, _ready_to_submit, operating)
from test_real_run_operating_bundle2 import _close, _moving  # noqa: E402
from test_real_run_operating_next_pallet import carry  # noqa: E402


def test_the_next_pallet_beside_the_first_ones_place_is_started_with_a_reverse(mcu_model, tmp_path):
    """The first transport whole, the second as far as its reverse and 0.2 m on from there: the SLAM stand-in holds the
    truck 1.5 m on, before the lift."""
    site = Site(tmp_path / "site", cfg_over=_approved_inside_free(_board_lift_identity(mcu_model)))
    state = tmp_path / "state"
    _closed_record(state)
    with operating(mcu_model, tmp_path, site, duration_s=2 * FULL_S, extra_argv=("--full-transport",),
                   recovery_state=state, model_args=(*LIFT_COUNTED, *LIFT_STALL_PROOF)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        xs = []
        try:
            carry(run, c, _ready_to_submit(c), 1, [], set())
            time.sleep(2.0)  # a person's pause, as the sibling test: 70 ms after the end the rearm was refused (ws1 29943)
            r = c.ask("rearm")
            assert r["t"] == "ack", r
            c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == r["control_gen"], 5)
            drop = c.status["placement"]["drop"]["pose"]
            assert c.ask("place", item="drop", id="D-S10", pose=[drop[0] - 0.8, drop[1], drop[2]])["t"] == "ack"
            r = c.ask("pallet_register", pallet_id="P-S10", pose=[PALLET[0], PALLET[1] + 0.15, PALLET[2] + 0.04])
            assert r["t"] == "ack", r
            begun = time.monotonic_ns()
            assert _confirm_pallet(c, r)["t"] == "ack"
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=r["targets_revision"])
            assert r["t"] == "ack", r
            mid = c.wait(lambda s: s["mission"]["status"] == "running", 60)["mission"]["mission_id"]
            end = time.monotonic() + 150
            while time.monotonic() < end and c.status["mission"]["status"] != "idle":
                xs.append(c.status["map"]["pose"]["x_m"])
                if min(xs) < xs[0] - 0.05 and xs[-1] > min(xs) + 0.2:
                    break
                time.sleep(0.05)
        finally:
            _close(run, c)
        rows = run.rows()
        path = [w for w in _events(rows, "warning") if w["kind"] == "case_a_path" and w["mission_id"] == mid][-1]
        assert "case_a:approach_reverse" in path["reasons"] and path["reverse_m"] > 0.05, (path, _explain(run))
        ahead_m = xs[:xs.index(min(xs)) + 1]  # the plan may drive ahead a piece before it backs up
        # the first reverse run, not the sum: a plan may back up twice and the loop above stops 0.2 m after the first
        # (ws1 30229: 0.73 m backed against a 1.0 m sum)
        first_m = path["reverse_runs_m"][0]
        assert max(ahead_m) - min(xs) == pytest.approx(first_m, abs=0.1), (xs[0], max(ahead_m), min(xs), path)
        assert xs[-1] > min(xs) + 0.2, (xs[-1], min(xs), _explain(run))
        back, ahead = ([w["written_ns"] for w in _moving(rows, sign) if w["written_ns"] > begun] for sign in (-1, 1))
        assert back and ahead and back[0] < ahead[-1], _explain(run)
