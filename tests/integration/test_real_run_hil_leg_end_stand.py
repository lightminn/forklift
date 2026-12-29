"""A gear change stood just outside the window the tracker ends the leg in, made on purpose (lead 2026-12-23: the five friction
transports never stood there, so the rule of #1096 was never used on the command line). The model's drive wheels are held
some millimetres before that window of the transport's gear change until the loop's stop for it is settled: the next leg starts from where the
truck stands, without a replan, and the transport runs to ``complete``. With ``real_cusp_stand_release`` off the same run
replans it (UBAI 1167679-1167681). Its own file: the realtime shards are dealt by file. CPU: 4 CPUs or more, as
test_real_run_hil.py."""

from __future__ import annotations

import signal
import subprocess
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
    FULL_DURATION_S, answer_until_ended, args_for, closed_record, last_end, session, transport_story)

FRICTION = ("--wheel-friction", "0.06:0.09")  # the board's wheel gains, and wheels that stand once they have stopped
WINDOW_M, CUSP_M = 0.008, 0.03  # the tracker's own window; the cusp's acceptance


def test_a_stand_just_before_the_gear_change_goes_on_without_a_replan(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, model_args=FRICTION, inject=("leg_end_block:0",),
                 extra_args=args_for(state), mode="default")
    code = None
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        outer = time.monotonic() + FULL_DURATION_S + 180
        answer_until_ended(c, run, outer - time.monotonic())
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    rt_evidence.run_end("leg_end_stand", last_end(rows), rows, out)
    try:
        judge(rows, code)
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc


def judge(rows, code) -> None:
    held, let_go = events(rows, "inject_block"), events(rows, "inject_unblock")
    assert len(held) == len(let_go) == 1, (held, let_go)
    assert let_go[0]["stopped"], "inconclusive: the leg ended in its window, no stand was made"
    results = events(rows, "mission_result")
    assert results and (results[-1]["outcome"], results[-1]["reason"]) == ("done", "complete"), results[-1:]
    assert code == 0, code
    # the stop the held wheels made is the first after them, and the decision is that very stop's
    stop = next(s for s in events(rows, "cusp_stall") if s["ns"] >= held[0]["ns"])
    assert (stop["reason"], stop["phase"], stop["leg"]) == ("no_progress", held[0]["phase"], held[0]["leg"]), stop
    mine = [r for r in results[-1].get("cusp_releases", []) if r["stop_t"] == stop["time_s"]]
    print("LEG_END_STAND", held, mine)
    assert len(mine) == 1 and (mine[0]["decision"], mine[0]["why"]) == ("released", None), mine
    assert WINDOW_M < mine[0]["remaining_m"] <= CUSP_M, mine
    again = [s for k in ("stop_replans", "blocked_replans") for s in results[-1].get(k, [])
             if stop["time_s"] <= s["time_s"] <= mine[0]["t"] + 2.0]
    assert not again, again
