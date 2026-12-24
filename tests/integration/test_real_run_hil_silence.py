"""The HIL command line with the board's STATEs cut for a while in the approach (the model's --state-silent-*: it runs on and takes
commands): the wheel counts carry the odometry over it and the full transport completes, by itself up to 5 s, after the
operator's press past the 10 s the map and the stand wait (config/real/obstacle_layer.yaml overdue_end). Its own file: the realtime shards are dealt by file. CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import signal
import subprocess
import time

import pytest

import rt_evidence
from test_mcu_host_pty import mcu_model  # noqa: F401
from test_real_run_hil import Runner, events, start_s10
from test_real_run_hil_transport import (FULL_DURATION_S, answer_until_ended, args_for, closed_record, explained, judge_full, last_end,
                                         record_status, session, transport_story)

CUT_MS = 1500  # after the wheels first turn: in the approach, as test_real_run_hil.py's STATE cut


@pytest.mark.parametrize("ms, press", [(300, False), (1000, False), (5000, False), (12_000, True)])
def test_a_silence_of_the_board_and_the_transport_completes(mcu_model, tmp_path, ms, press):  # noqa: F811
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=args_for(state), mode="default",
                 model_args=("--state-silent-moving-ms", str(CUT_MS), "--state-silent-ms", str(ms)))
    opened_seen, code, pressed = False, None, False
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        t_end = time.monotonic() + 180
        while time.monotonic() < t_end and not opened_seen:
            c.check_started()
            opened_seen = record_status(state) == "open"
            s = c.status or {}
            if (s.get("operator_wait") or {"left_s": 0.0})["left_s"] is None and not s["operator_wait"]["resume"]:
                assert s["permit"]["state"] == "REARMING", s["permit"]
                r = c.ask("mission_resume", mission_id=s["mission"]["mission_id"], wait_id=s["operator_wait"]["id"])
                assert r["t"] == "ack" or r.get("reason") == "stale_wait", r
                pressed = True
            if s.get("operator_request") is not None:
                break
            time.sleep(0.05)
        outer = time.monotonic() + FULL_DURATION_S + 180
        answered = answer_until_ended(c, run, outer - time.monotonic())
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    rt_evidence.run_end(f"transport_silence_{ms}", last_end(rows), rows, out)
    carried = [w for w in events(rows, "warning") if w["kind"] == "silence_carried"]
    print("SILENCE", ms, pressed, [{k: round(w[k], 4) for k in ("gap_s", "moved_m", "limit_m")} for w in carried],
          sum(e.get("event") == "rearm_asked" for e in events(rows, "permit")), flush=True)
    assert len(carried) == 1 and carried[0]["moved_m"] <= carried[0]["limit_m"], carried
    assert carried[0]["gap_s"] == pytest.approx(ms / 1000, abs=0.1) and carried[0]["phase"] == "approach"
    assert pressed is press
    try:
        judge_full(rows, code, state, opened_seen, answered)
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc
