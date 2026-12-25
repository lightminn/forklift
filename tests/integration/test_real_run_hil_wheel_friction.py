"""The runs of the HIL command line on wheels that stick (docs/validation/2026-12-22-low-speed-start/README.md): the MCU
model's ``--wheel-friction`` with the board's wheel gains, one side needing 0.06 of duty from a stand and the other 0.09
(the truck's 2026-12-21/22 records: 0.04-0.08). The full transport runs to ``complete``: every start ends with both wheels
turning, none is a fault of the wheel watch nor a stall. And a wheel whose encoder never counts still stops the run.
Its own file: the realtime shards are dealt by file. CPU: 4 CPUs or more, as test_real_run_hil.py."""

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
    FULL_DURATION_S, answer_until_ended, args_for, closed_record, judge_full, last_end, record_status, session,
    transport_story)

FRICTION = ("--wheel-friction", "0.06:0.09")
STALLS = ("no_progress", "end_stall", "stalled")
HOME_SHORT_M = 0.02


def arrived_near_home(warning) -> bool:
    """The return's own end alone may be a stand short of it, warned of and within 2 cm: in the last 1.6 cm the permission
    stops the truck for a tick or two at a time, and 0.01 m/s does not free a stuck wheel (lead 2026-12-26)."""
    return warning.get("phase") == "return_home" and warning["position_error_m"] <= HOME_SHORT_M


def judge_starts(rows) -> None:
    head = events(rows, "head")
    assert head and head[0].get("wheel_start") == "on", head[:1]
    starts = events(rows, "wheel_start")
    assert starts, "no start in the record"
    print("WHEEL_STARTS", len(starts), "s", max(s["s"] for s in starts), "duty",
          max(w["duty"] for s in starts for w in s["wheels"]), "other_m",
          max(abs(w["other_m"]) for s in starts for w in s["wheels"]))
    assert max(s["s"] for s in starts) < 3.0, starts
    assert not events(rows, "wheel_dead"), events(rows, "wheel_dead")[:1]
    raised = [q for q in events(rows, "frame_queued") if q.get("wheel_start")]
    # a start alone may ask 0.09 (lead 2026-12-22); without the pocket gate 0.06 holds at the pallet, and the way there, the
    # transport and the way home keep the session's 0.20 (lead 2026-12-24, ``RealLoop._speed_cap``)
    assert raised and all(abs(q["speed_mps"]) <= 0.09 + 1e-9 for q in raised), raised[:1]
    fastest, phase = {}, None
    for r in rows:
        if r.get("t") == "tick":
            phase = r.get("phase")
        elif r.get("t") == "frame_queued" and r.get("purpose") == "drive" and not r.get("wheel_start"):
            fastest[phase] = max(fastest.get(phase, 0.0), abs(r["speed_mps"]))
    print("FASTEST", fastest)
    near = ("insert", "extract", "withdraw")
    assert set(near) <= set(fastest) and all(
        v <= (0.06 if p in near else 0.20) + 1e-9 for p, v in fastest.items()), fastest
    stood = [s for r in events(rows, "mission_result") for s in r.get("stop_replans", []) if s.get("reason") in STALLS]
    # an end stall arrives and a creep given back goes on, both with a warning (as the swing creep's HIL judges them)
    stood += [w for w in events(rows, "warning") if w.get("kind") in ("mid_leg_stall", "swing_creep_stalled")]
    stood += [w for w in events(rows, "warning") if w.get("kind") == "endpoint_off_tolerance" and w.get("end_stall")
              and not arrived_near_home(w)]
    assert not stood, stood[:3]


def test_only_the_returns_own_end_may_be_short_and_no_more_than_2_cm():
    short = {"t": "warning", "kind": "endpoint_off_tolerance", "phase": "return_home", "position_error_m": 0.00895,
             "end_stall": True}
    assert arrived_near_home(short)
    assert not arrived_near_home({**short, "position_error_m": 0.021})
    assert not arrived_near_home({**short, "phase": "transport"})


def test_the_full_transport_on_wheels_that_stick(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, model_args=FRICTION, extra_args=args_for(state),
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
    rt_evidence.run_end("transport_wheel_friction", last_end(rows), rows, out)
    try:
        judge_full(rows, code, state, opened_seen, answered)
        judge_starts(rows)
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc


def test_a_wheel_that_never_counts_still_stops_the_run(mcu_model, tmp_path):
    out = tmp_path / "run"
    out.mkdir()
    run = Runner(mcu_model, out, duration_s=60, model_args=(*FRICTION, "--encoder-frozen", "1"))
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        c.wait(lambda s: s["permit"]["state"] == "LATCHED", 40)
        run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    dead = events(rows, "wheel_dead")
    assert dead and dead[0]["wheel"] == 1 and dead[0]["other_m"] <= 0.075, dead[:1]
    # the board's own ENCODER_STUCK may come first at the start's 0.09 m/s: that flag breaks the odometry too
    why = " ".join(str(d["reason"]) for d in events(rows, "stop_decision"))
    assert "watch_wheel" in why or "odometry_break" in why, events(rows, "stop_decision")[:3]
