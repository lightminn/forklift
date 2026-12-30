"""The HIL command line on a computer that stops for a moment (the runner's process is stopped and let go on, the MCU model and
the SLAM go on): one late tick in each of four stages, under the loop's limit, and the full transport still runs to ``complete``, also one
so late that the board has let go by itself (the new ARM comes without a person); a
runner late all the time stands with its mission within the slow hold's 10 s, until a person goes on.
Its own file: the realtime shards are dealt by file.
CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
import rt_evidence  # noqa: E402
from forklift_core.live.real_loop import LATE_START_S  # noqa: E402
from test_real_run_hil import (  # noqa: E402,F401 -- the fixture
    Runner,
    events,
    explained,
    mcu_model,
    start_s10,
)
from test_real_run_hil_transport import (  # noqa: E402
    FULL_DURATION_S,
    answer_until_ended,
    args_for,
    closed_record,
    judge_full,
    last_end,
    record_status,
    session,
    transport_story,
)

STAGES = ("insert", "lift", "transport", "return_home")
LONG_S = 0.300  # the board's command has run out: it stops and disarms by itself
STOP_S = 0.062  # the next start comes 62 to 82 ms after the one before: under the loop's LATE_START_S (60 ms until 2026-12-28)


class Stopper(threading.Thread):
    """Stops the runner's process ``stop_s`` long: once in each of ``stages``, 1 s after it drives there; or, ``every_s`` given,
    again and again from the first of them on."""

    def __init__(self, c, run, stages, every_s=None, stop_s=STOP_S):
        super().__init__(daemon=True)
        self.stop_s = stop_s
        self.c, self.run_, self.stages, self.every_s, self.at, self.over = c, run, list(stages), every_s, [], threading.Event()

    def pause(self, phase):
        os.kill(self.run_.proc.pid, signal.SIGSTOP)
        time.sleep(self.stop_s)
        os.kill(self.run_.proc.pid, signal.SIGCONT)
        self.at.append((phase, time.monotonic_ns()))

    def run(self):
        since = {}
        while not self.over.is_set() and self.run_.proc.poll() is None:
            s = self.c.status
            phase = None if s is None or s["permit"]["state"] != "DRIVING" else (s.get("mission") or {}).get("phase")
            if phase in self.stages and time.monotonic() - since.setdefault(phase, time.monotonic()) > 1.0:
                self.pause(phase)
                if self.every_s is None:
                    self.stages.remove(phase)
                else:
                    while not self.over.wait(self.every_s) and self.c.status["permit"]["state"] in ("DRIVING", "REARMING", "ARMING"):
                        self.pause(phase)
                    return
            time.sleep(0.01)


def told(rows, stopper) -> list:
    holds = events(rows, "slow_hold")
    ivs = [r["interval_s"] for r in events(rows, "tick") if r.get("interval_s")]
    print("LATE_TICKS", {"stops": [p for p, _ in stopper.at], "asked": sum(e.get("event") == "rearm_asked" for e in events(rows, "permit")), "holds": [(h["event"], h.get("phase"), h.get("why")) for h in holds][:24],
                         "longest_ms": round(1e3 * max(ivs), 1) if ivs else None}, flush=True)
    return holds


@pytest.mark.parametrize("stop_s", [STOP_S, LONG_S])
def test_one_late_tick_in_each_of_four_stages_and_the_transport_completes(mcu_model, tmp_path, stop_s):  # noqa: F811
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=args_for(state), mode="default")
    opened_seen, code = False, None
    with session(run) as c, explained(run):
        stopper = Stopper(c, run, STAGES, stop_s=stop_s)
        start_s10(c, answer=False)
        stopper.start()
        t_end = time.monotonic() + 120
        while time.monotonic() < t_end and not opened_seen:
            c.check_started()
            opened_seen = record_status(state) == "open"
            if c.status is not None and c.status.get("operator_request") is not None:
                break
            time.sleep(0.05)
        outer = time.monotonic() + FULL_DURATION_S + 180
        answered = answer_until_ended(c, run, outer - time.monotonic())
        stopper.over.set()
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    rt_evidence.run_end("transport_late_ticks", last_end(rows), rows, out)
    holds = told(rows, stopper)
    try:
        judge_full(rows, code, state, opened_seen, answered, stood=True)
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc
    assert sorted(p for p, _ in stopper.at) == sorted(STAGES)
    if stop_s > LATE_START_S:  # a shorter one need not stand the truck
        assert {h["phase"] for h in holds if h["event"] == "start"} >= set(STAGES), holds
    assert all(h["why"] == "resumed" for h in holds if h["event"] == "end"), holds
    assert stop_s < LONG_S or sum(e.get("event") == "rearm_asked" for e in events(rows, "permit")) >= len(STAGES)


def test_a_runner_late_all_the_time_is_kept_for_a_person_who_goes_on(mcu_model, tmp_path):  # noqa: F811
    """It stands disarmed with its mission until the person asks to go on, the computer well again: the transport completes."""
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=args_for(state), mode="default")
    opened_seen, code = False, None
    with session(run) as c, explained(run):
        stopper = Stopper(c, run, ("insert",), every_s=0.025)
        start_s10(c, answer=False)
        stopper.start()
        c.wait(lambda s: (s.get("operator_wait") or {"left_s": 0.0})["left_s"] is None or s["permit"]["state"] == "LATCHED", 180)
        stopper.over.set()
        stopper.join(5)
        assert c.status["permit"]["state"] == "REARMING", c.status["permit"]
        opened_seen = record_status(state) == "open"
        time.sleep(15.0)  # longer than anything that ends by itself
        c.wait(lambda s: s["permit"]["state"] == "REARMING" and s["operator_wait"]["left_s"] is None, 5)
        r = c.ask("mission_resume", mission_id=c.status["mission"]["mission_id"])
        assert r["t"] == "ack", r
        outer = time.monotonic() + FULL_DURATION_S + 180
        answered = answer_until_ended(c, run, outer - time.monotonic())
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    rt_evidence.run_end("transport_kept", last_end(rows), rows, out)
    told(rows, stopper)
    first = next(h for h in events(rows, "slow_hold") if h["event"] == "start")
    kept = next(w for w in events(rows, "warning") if w["kind"] == "kept_for_person")
    print("KEPT", kept["why"], round(kept["time_s"] - first["time"], 2), flush=True)
    assert kept["time_s"] - first["time"] < 10.5
    try:
        judge_full(rows, code, state, opened_seen, answered)
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc
