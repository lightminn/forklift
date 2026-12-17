"""The full transport through the HIL command line with ``--swing-creep on`` (docs/plans/2026-12-18-swing-creep.md):
the same run and judgement as test_real_run_hil_transport.py's first test, and the option's own -- it is in the head
row, its slower creep (0.015 m/s) was written in transport or return_home, and no leg stood still for it (no
``mid_leg_stall``, no cusp ``no_progress`` or ``end_stall``, counted on the warnings and the cusp rows written). Its own
file: the realtime shards are dealt by file. CPU: 4 CPUs or more, as test_real_run_hil.py."""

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
    slow = [q["speed_mps"] for _seq, (ph, q) in stage_of_frames(rows).items()
            if ph in ("transport", "return_home") and abs(abs(q["speed_mps"]) - SWING_CREEP_FLOOR_MPS) < 1e-4]
    assert slow, "no DRIVE at the swing creep's speed was written in transport or return_home"
    stood = [w for w in events(rows, "warning") if w.get("kind") == "mid_leg_stall"]
    stood += [c for c in events(rows, "cusp_stall") if c.get("reason") in STALLS]
    assert not stood, stood[:3]


def test_the_full_transport_with_the_swing_creep_on(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=args_for(state) + ["--swing-creep", "on"],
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
