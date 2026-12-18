"""The full transport through the HIL command line with the swing creep on by default (docs/plans/2026-12-18-swing-
creep.md, lead 2026-12-18): the same run and judgement as test_real_run_hil_transport.py's first test, and the option's
own -- ``on`` in the head row without the argument, a leg halved in a mission's result (``swing_creep.legs``; a 0.015 m/s
DRIVE alone may be the plain creep or the end's slowing, Codex P2-5), and no leg stood still for it: no ``mid_leg_stall``
warning, no stop replan of a stall reason, no leg given its creep back (``swing_creep_stalled``), no arrival on an end
stall (the endpoint warning's ``end_stall``; Codex impl round 1 P2-4). ``ticks`` counts only ticks that sent less for the half (at least 25). Its own file: the
realtime shards are dealt by file. CPU: 4 CPUs or more, as test_real_run_hil.py."""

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

from forklift_core.mission.core import SWING_CREEP_FLOOR_MPS  # noqa: E402

STALLS = ("no_progress", "end_stall", "stalled")


def judge_swing(rows) -> None:
    head = events(rows, "head")
    assert head and head[0].get("swing_creep") == "on", head[:1]
    results = events(rows, "mission_result")
    halved = [r["swing_creep"] for r in results if r.get("swing_creep")]
    # half a second of ticks that sent less for the half (Codex impl round 2 P2-3: one decision a late wait replaced
    # proves nothing)
    assert halved and sum(h["ticks"] for h in halved) >= 25, results
    slow = [q["speed_mps"] for _seq, (ph, q) in stage_of_frames(rows).items()
            if ph in ("transport", "return_home") and abs(abs(q["speed_mps"]) - SWING_CREEP_FLOOR_MPS) < 1e-4]
    assert slow, "no DRIVE at the swing creep's speed was written in transport or return_home"
    stood = [w for w in events(rows, "warning") if w.get("kind") in ("mid_leg_stall", "swing_creep_stalled")]
    stood += [w for w in events(rows, "warning") if w.get("kind") == "endpoint_off_tolerance" and w.get("end_stall")]
    stood += [s for r in results for s in r.get("stop_replans", []) if s.get("reason") in STALLS]
    assert not stood, stood[:3]
    print("SWING_CREEP", [{**h, "mission": r.get("mission_id")} for r in results for h in [r.get("swing_creep")] if h])


def test_the_full_transport_with_the_swing_creep_on_by_default(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=args_for(state),  # the default: on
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
    rt_evidence.run_end("transport_swing_creep", last_end(rows), rows, out)
    try:
        judge_full(rows, code, state, opened_seen, answered)
        judge_swing(rows)
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc
