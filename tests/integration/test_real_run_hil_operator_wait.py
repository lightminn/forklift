"""docs/plans/2026-12-17-operator-loss-pause.md on the MCU model: the operator's page goes away and comes back during the
insertion, the withdrawal and the return, and its answers in the transport -- the truck stands armed for longer than the ten
seconds that ended the truck's mission on 2026-12-28, goes on by itself once the same page answers again, and the mission
completes; another screen that takes the control ends it.
CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import asyncio
import contextlib
import json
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
from test_real_run_hil import (  # noqa: E402,F401 -- mcu_model is the module's fixture
    Runner, events, explained, mcu_model, start_s10)
from test_real_run_hil_transport import (  # noqa: E402
    FULL_DURATION_S, answer_until_ended, args_for, closed_record, judge_full, session, transport_story)


def phase_now(run) -> str | None:
    """The mission stage of the newest whole tick row."""
    with contextlib.suppress(OSError):
        with open(run.out / "run.jsonl", "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 200_000))
            for line in reversed(f.read().split(b"\n")[1:-1]):
                with contextlib.suppress(ValueError):
                    row = json.loads(line)
                    if row.get("t") == "tick":
                        return row.get("phase")
    return None


def reach(c, run, phase, timeout_s=400) -> list:
    """Into ``phase``, every operator check on the way confirmed: the kinds answered."""
    seen, kinds, end = set(), [],  time.monotonic() + timeout_s
    while time.monotonic() < end:
        if phase_now(run) == phase:
            time.sleep(1.0)
            return kinds
        op = None if c.status is None else c.status.get("operator_request")
        if op is not None and op["serial"] not in seen:
            seen.add(op["serial"])
            r = c.ask("operator_answer", kind=op["kind"], serial=op["serial"],
                      verdict=rt_evidence.looked_at(run.out / "axis.log", op))
            kinds += [op["kind"]] if r["t"] == "ack" else []
        assert run.proc.poll() is None and (c.status is None or c.status["permit"]["state"] != "LATCHED"), c.status
        time.sleep(0.05)
    raise AssertionError(f"no {phase}: {phase_now(run)}")


def leave(c) -> None:
    c.lease = None
    asyncio.run_coroutine_threadsafe(c.ws.close(), c.loop).result(5)


def come_back(c) -> None:
    """The page opened again takes the control back and answers; no press (the lead, 2026-12-28)."""
    c.status = None
    asyncio.run_coroutine_threadsafe(c._open(), c.loop).result(15)  # noqa: SLF001 -- the page opened again
    take_back(c)


def take_back(c) -> None:
    s = c.wait(lambda s: s["operator_wait"] is not None, 5)
    assert 200.0 < s["operator_wait"]["left_s"] < 300.0 and s["operator_wait"]["client_id"] == c.client_id
    lease = c.ask("lease_request")
    assert lease["t"] == "ack", lease
    c.lease = lease["lease_id"]
    c.wait(lambda s: s["operator_wait"] is None and s["permit"]["state"] == "DRIVING", 5)


def started(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    return Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=args_for(state), mode="default"), state


def test_a_page_lost_in_every_stage_still_completes(mcu_model, tmp_path):
    run, state = started(mcu_model, tmp_path)
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        answered = reach(c, run, "insert")
        leave(c)
        time.sleep(12.0)
        come_back(c)
        answered += reach(c, run, "transport")
        c.lease = None  # the link slow, not gone: nothing answered, the connection open
        time.sleep(15.0)
        take_back(c)
        for phase in ("withdraw", "return_home"):  # the truck's third loss of 2026-12-28 was in the withdrawal
            answered += reach(c, run, phase)
            leave(c)
            time.sleep(12.0)
            come_back(c)
        outer = time.monotonic() + FULL_DURATION_S
        answered += answer_until_ended(c, run, FULL_DURATION_S)
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    try:
        judge_full(rows, code, state, True, answered)
        waits = [(e["event"], e["phase"], e.get("why")) for e in events(rows, "operator_wait")]
        assert waits == [w for p in ("insert", "transport", "withdraw", "return_home")
                         for w in (("start", p, None), ("end", p, "resumed"))], waits
        marks = events(rows, "operator_wait")
        spans = [(a["time"], b["time"]) for a, b in zip(marks[::2], marks[1::2])]
        tick = next(iter(events(rows, "tick")))
        zero_ns = tick["ns"] - round(tick["core_t"] * 1e9)
        spans = [(zero_ns + round(a * 1e9), zero_ns + round(b * 1e9)) for a, b in spans]
        queued, held = events(rows, "frame_queued")[::-1], [0] * len(spans)
        for w in events(rows, "frame_written"):
            for k, (a, b) in enumerate(spans):
                if w["kind"] == "DRIVE" and a <= w["written_ns"] < b:
                    q = next(q for q in queued if q["seq"] == w["seq"] and q["decided_ns"] <= w["written_ns"])
                    assert q["purpose"] == "hold" and q["speed_mps"] == 0.0, (w, q)
                    held[k] += 1
        assert min(held) > 100 and held[1] > 200, held
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc


def test_another_screen_that_takes_the_control_disarms_and_ends(mcu_model, tmp_path):
    run, _state = started(mcu_model, tmp_path)
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        reach(c, run, "approach", 60)
        leave(c)
        time.sleep(12.0)
        c.status, c.client_id = None, "another"
        asyncio.run_coroutine_threadsafe(c._open(), c.loop).result(15)  # noqa: SLF001
        assert c.wait(lambda s: s["operator_wait"] is not None, 5)["permit"]["state"] == "DRIVING"  # seeing it ends nothing
        assert c.ask("lease_request")["t"] == "ack"
        s = c.wait(lambda s: s["permit"]["state"] in ("LATCHED", "OFF"), 5)
        assert s["mission"]["end_reason"] == "real:operator_lost" and s["operator_wait"] is None, s
        run.finish(signal.SIGTERM, timeout=60)
    rows = run.rows()
    start, end = events(rows, "operator_wait")
    assert end["why"] == "operator_lost" and end["length_s"] > 11.0, end
    tick = next(iter(events(rows, "tick")))
    ended_ns = tick["ns"] + round((end["time"] - tick["core_t"]) * 1e9)
    disarms = [w["written_ns"] for w in events(rows, "frame_written") if w["kind"] == "DISARM"
               and w["written_ns"] >= ended_ns]
    assert disarms and disarms[0] - ended_ns < 60_000_000, (ended_ns, disarms[:3])
