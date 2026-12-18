"""The full transport through the HIL command line with the cusp presteer on (docs/plans/2026-12-19-cusp-presteer.md,
lead 2026-12-19, off by default): the same run and judgement as test_real_run_hil_transport.py's first test, and the
option's own -- ``on`` in the head row, at least one stage that ended ``steered`` and none ``timeout``, zero-wheel
steering DRIVEs written for a leg after a cusp (``frame_queued``'s ``presteer.leg`` 1 or more, Codex plan r2 P2-5) and a
moving DRIVE of that phase written after them, and no leg that stood still for a stall: no cusp ``no_progress``, no end
stall arrival, no stop replan of a stall reason. Its own file: the realtime shards are dealt by file. CPU: 4 CPUs or
more, as test_real_run_hil.py."""

from __future__ import annotations

import subprocess
import signal
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
import rt_evidence  # noqa: E402
from test_real_run_hil import Runner, events, explained, mcu_model, start_s10  # noqa: E402,F401 -- the fixture
from test_real_run_hil_transport import (  # noqa: E402
    FULL_DURATION_S, answer_until_ended, args_for, closed_record, judge_full, last_end, record_status, session,
    stage_of_frames, transport_story)


STALLS = ("no_progress", "end_stall", "stalled")


def judge_presteer(rows) -> None:
    head = events(rows, "head")
    assert head and head[0].get("cusp_presteer") == "on", head[:1]
    ws = [w for w in events(rows, "warning") if w.get("kind") == "cusp_presteer"]
    st_ = [w.get("status") for w in ws]
    assert "steered" in st_ and "timeout" not in st_, ws
    frames = sorted(stage_of_frames(rows).values(), key=lambda pq: pq[1]["decided_ns"])
    # Codex plan r3 P2-7: a ``steer`` frame written as a DRIVE (a hold that replaced it carries the mark too), on a leg
    # after a cusp whose stage ended ``steered``, then a moving DRIVE of that phase
    # (Codex r4 P2-5: by the stage's own install time -- a replanned path reuses its leg numbers)
    done = {w["stage_s"] for w in ws if w.get("status") == "steered" and int(w.get("leg", 0)) >= 1}
    steering = [(ph, q) for ph, q in frames if q.get("purpose") == "drive" and (q.get("presteer") or {}).get("step")
                == "steer" and q["presteer"]["stage_s"] in done]
    assert steering, f"no steering DRIVE written for a leg after a cusp that ended steered: {sorted(done)}"
    stage = [q for ph, q in frames if q.get("presteer") and q["presteer"]["step"] != "move"]
    assert all(float(q["speed_mps"]) == 0.0 for q in stage), stage[:3]
    # Codex r7 P2: the move of that same stage's leg (marked ``move`` with its install time), not a later path's
    moved = {q["presteer"]["stage_s"] for ph, q in frames if (q.get("presteer") or {}).get("step") == "move"
             and q.get("purpose") == "drive" and float(q["speed_mps"]) != 0.0}
    assert {q["presteer"]["stage_s"] for _, q in steering} & moved, "no moving DRIVE on a leg after its standing steer"
    results = events(rows, "mission_result")
    stood = [w for w in events(rows, "warning") if w.get("kind") == "endpoint_off_tolerance" and w.get("end_stall")]
    stood += [s for r in results for s in r.get("stop_replans", []) if s.get("reason") in STALLS]
    assert not stood, stood[:3]
    assert [r["cusp_presteer"] for r in results if r.get("cusp_presteer")], results
    print("CUSP_PRESTEER", [{**r["cusp_presteer"], "mission": r.get("mission_id")} for r in results
                            if r.get("cusp_presteer")])


def test_the_full_transport_with_the_cusp_presteer_on(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=[*args_for(state), "--cusp-presteer", "on"],
                 mode="default")
    opened_seen, code = False, None
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        t_end = time.monotonic() + 120
        while time.monotonic() < t_end and not opened_seen:
            c.check_started()
            opened_seen = record_status(state) == "open"
            if c.status is not None and c.status.get("operator_request") is not None:
                break
            time.sleep(0.05)
        outer = time.monotonic() + FULL_DURATION_S + 180
        answered = answer_until_ended(c, run, outer - time.monotonic())
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    rt_evidence.run_end("transport_cusp_presteer", last_end(rows), rows, out)
    try:
        judge_full(rows, code, state, opened_seen, answered)
        judge_presteer(rows)
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc
