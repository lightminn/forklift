"""The pallet where ws1 30116's stand had it, (4.0, -1.5, -90 deg), on the floor: carried there and back in one
operating run, so the second pick's approach backs up about 2.5 m and turns on a cusp before its alignment straight,
where 30116 stopped 4.3 cm / 3.3 deg out and the mission ended (docs/plans/2026-12-18-approach-stop-replan.md). Without
the stand (lead 2026-12-18): since #1022 the body may not pass over a stand and no way to a -90 deg stand there is found
-- what is checked is the approach turning back, not the stand. Both carries must complete. An approach replan is
evidenced only by a ``stop_replans`` row of the approach with ``status == "success"`` in a mission result, printed with
each run: a run whose cusps are met needs none. A file of its own: the realtime shards are dealt by file. CPU: 4 CPUs or
more, as test_real_run_hil.py."""

from __future__ import annotations

import contextlib
import json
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
    _closed_record, _events, _explain, _ready_to_submit, operating, self_answers)
from test_real_run_operating_next_pallet import carry  # noqa: E402
from test_real_run_operating_raised_drop import carries  # noqa: E402

DROP_30116 = [4.0, -1.5, -math.pi / 2]


def test_the_pallet_where_ws1_30116_stood_is_carried_there_and_back_with_its_approach_replanned_if_it_stops(
        mcu_model, tmp_path, capsys):
    site = Site(tmp_path / "site", cfg_over=_approved_inside_free(_board_lift_identity(mcu_model)), record_over=carries)
    state = tmp_path / "state"
    _closed_record(state)
    with operating(mcu_model, tmp_path, site, duration_s=2 * FULL_S, extra_argv=("--full-transport",),
                   recovery_state=state, model_args=(*LIFT_COUNTED, *LIFT_STALL_PROOF)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        answered, seen = [], set()
        try:
            reg = _ready_to_submit(c)
            r = c.ask("place", item="drop", id="D-S10", pose=DROP_30116, surface_m=0.0)
            assert r["t"] == "ack", r
            carry(run, c, {**reg, "targets_revision": r["targets_revision"]}, 1, answered, seen)
            time.sleep(2.0)
            r = c.ask("rearm")
            assert r["t"] == "ack", r
            c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == r["control_gen"], 5)
            (put,) = c.status["placement"]["put_down"]
            assert c.ask("place", item="drop", id="D-S10", pose=PALLET, surface_m=0.0)["t"] == "ack"
            r = c.ask("pallet_register", pallet_id="P-S10", pose=put["pose"])
            assert r["t"] == "ack", r
            carry(run, c, r, 1, answered, seen)  # the same pallet: one is down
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
            rt_evidence.run_end("operating_floor_drop_cusp", {**said, "reason": "mission_done"} if whole else said,
                                run.rows(), run.out)
    rows = run.rows()
    end = _events(rows, "end")[-1]
    assert [e["reason"] for e in end["results"]] == ["complete", "complete"], end["results"]
    assert not answered and [k for k, _ in self_answers(run.rows())] == ["lifted", "settled", "withdrawn"] * 2, answered
    assert code == 0, end
    results = [r for r in rows if r.get("t") == "mission_result"] or end.get("results") or []
    taken = [[x for x in (r.get("stop_replans") or []) if x.get("phase") == "approach"] for r in results]
    with capsys.disabled():
        print("APPROACH_REPLANS", json.dumps([[{k: x.get(k) for k in ("time_s", "reason", "status", "length_m")}
                                                for x in t] for t in taken]))
    for t in taken:
        assert all(x.get("status") in ("success", "timeout") for x in t), taken
        assert not any(x.get("status") == "timeout" for x in t), taken  # a replan asked was answered in time
