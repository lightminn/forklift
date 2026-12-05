"""Transport plan PR-a 11 (docs/plans/2026-12-03-real-full-pipeline.md): the full transport mission through the HIL
command line -- ``tools/real_autonomy.py --run --hil --full-transport --recovery-state DIR`` on the MCU model behind
the runner's own pty, with the recovery claim on that pty. One run from the start to ``complete``: the operator's
answers (lifted, settled, withdrawn), every stage judged on what was written (the driving legs on moving DRIVEs, lift
and lower on wheels 0 with the lift target changing, settle and home_settle on wheels 0), the insert record opened
before the insertion and closed as ``withdrawn``, the closing's DISARM answered, ``done`` and exit 0. Then the three
record cases the claim meets: a run stopped with its insert record open leaves it open for the next claim (no
motion), and a missing or a broken record opens unconfirmed (no motion).

The synthetic LiDAR's pallet box is fixed: in the full transport it leaves the scan once the pallet is loaded
(``make_hil_sources``; PR-c's moving model replaces this). The synthetic scan and the identity SLAM come from the same
pose, so nothing here is evidence of position accuracy or pocket contact.
CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import contextlib
import json
import signal
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
from test_real_run_hil import (  # noqa: E402,F401 -- mcu_model is the module's fixture
    Console, Runner, complete, end_of, events, explained, frame_purpose, mcu_model, start_s10)

from forklift_core.live import recovery_record as rec  # noqa: E402

FULL_DURATION_S = 900  # the HIL run's own deadline: the full transport's legs at HIL speed fit well inside
DRIVING = ("extract", "transport", "withdraw", "return_home")
STANDING = ("lift", "lower", "settle", "home_settle")


@contextlib.contextmanager
def session(run: Runner):
    """The console on the runner, and the runner always reclaimed whatever fails (Codex round 24 P2): the console's own
    close may fail or time out, the runner is then signalled and, failing that, killed."""
    c = None
    try:
        c = Console(run.port)
        yield c
    finally:
        if c is not None:
            with contextlib.suppress(Exception):
                c.close()
        if run.proc.returncode is None:  # not reaped by the test itself
            try:
                run.finish(signal.SIGTERM)
            except Exception:  # noqa: BLE001 -- a runner that will not end is killed, with this run's MCU model
                run.kill()
                kill_model_of(run)


def kill_model_of(run: Runner) -> None:
    """This run's MCU model (its own session: the runner's kill does not reach it; Codex round 24-25 P2) -- found by
    this run's own accept-log path as one argument of its command line, this user's processes only."""
    import os

    mark = str(run.out / "accept.log").encode()
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            if os.stat(f"/proc/{pid}").st_uid != os.getuid():
                continue
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                if mark not in f.read().split(b"\0"):  # one whole argument, not a prefix of another path
                    continue
            os.kill(int(pid), signal.SIGKILL)
        except (OSError, ProcessLookupError):
            continue


def closed_record(state: Path) -> None:
    state.mkdir(parents=True, exist_ok=True)
    (state / rec.RECORD_NAME).write_text(json.dumps({
        "schema": 1, "status": "closed", "generation": "run-0", "recovery_id": None, "opened": None, "grant": None,
        "closed": {"time_unix": 1.0, "how": "field_recovery", "by": "run-0"}}))


def record_status(state: Path) -> str | None:
    """The record file read without its lock while a run goes on (a test holding the lock would make the run's guard
    read ``busy`` -- on a half-sent DRIVE a stop). Writes are atomic renames, so a plain read sees a whole file."""
    try:
        return json.loads((state / rec.RECORD_NAME).read_text()).get("status")
    except (OSError, ValueError):
        return None


def attempt_submit(c: Console) -> dict:
    """The S10 start steps on a run whose claim restored a field recovery, each reply kept (none of them is required to
    pass but the lease): the submit's reply is what the recovery guard answered (Codex round 22 P2)."""
    c.wait(lambda s: s["permit"]["state"] == "OFF" and s.get("standing"), 15)
    lease = c.ask("lease_request")
    assert lease["t"] == "ack", lease
    c.lease = lease["lease_id"]
    replies = {"bypass": c.ask("check_bypass", check="d5_pocket", on=True),
               "register": c.ask("pallet_register", pallet_id="P-S10", pose=[2.6, 0.0, 0.0])}
    time.sleep(0.8)
    replies["start"] = c.ask("operator_start")
    replies["submit"] = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                              targets_revision=c.status["targets_revision"])
    replies["status"] = dict(c.status)
    time.sleep(5)
    return replies


def assert_restored_and_held(rows, replies) -> None:
    """The claim restored the field recovery (its event, the console's ``field_recovery``), the submit was refused and
    nothing moved."""
    assert [e for e in events(rows, "recovery_record") if e.get("event") == "restored"], "no restore"
    assert replies["status"]["field_recovery"] is not None, replies["status"]
    # the submit reached the mission guard and was refused for the recovery (Codex round 23 P2), not for anything else
    assert replies["submit"]["t"] != "ack" and "recovery_required" in json.dumps(replies["submit"]), replies
    assert not [q for q in events(rows, "frame_queued") if q["speed_mps"] != 0.0]


def args_for(state: Path) -> list:
    return ["--full-transport", "--recovery-state", str(state)]


def answer_until_ended(c: Console, run: Runner, timeout_s: float) -> list:
    """Every operator request answered ``confirm`` until the runner process ends by itself (``mission_done`` through
    the closing -- whose ticks publish no status, so the console's LATCHED may never be seen; Codex round 23 P2) or
    the permit latches; the kinds answered."""
    answered, seen = [], set()
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if run.proc.poll() is not None:
            return answered
        s = c.status
        if s is not None and s["permit"]["state"] == "LATCHED":
            return answered
        op = None if s is None else s.get("operator_request")
        if op is not None and op["serial"] not in seen:
            seen.add(op["serial"])
            try:
                r = c.ask("operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")
            except AssertionError:
                if run.proc.poll() is not None:
                    return answered  # the run ended while asking
                raise
            assert r["t"] == "ack", r
            answered.append(op["kind"])
        time.sleep(0.05)
    raise AssertionError(f"not ended in {timeout_s} s; answered {answered}; status {c.status}")


def stage_of_frames(rows) -> dict:
    """Each written DRIVE (by seq) with the mission stage of the tick that queued it."""
    phase_at, out = [], {}
    for r in rows:
        if r.get("t") == "tick":
            phase_at.append((r["ns"], r.get("phase")))
    queued = frame_purpose(rows)
    for w in events(rows, "frame_written"):
        if w["kind"] != "DRIVE" or w["seq"] not in queued:
            continue
        q = queued[w["seq"]]
        ph = None
        for ns, p in phase_at:
            if ns > q["decided_ns"]:
                break
            ph = p
        out[w["seq"]] = (ph, q)
    return out


def test_the_full_transport_runs_to_complete_with_its_record_closed_as_withdrawn(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=args_for(state))
    opened_seen, code = False, None
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        # the insert record opens before the insertion (read while the run goes on)
        t_end = time.monotonic() + 120
        while time.monotonic() < t_end and not opened_seen:
            opened_seen = record_status(state) == "open"
            if c.status is not None and c.status.get("operator_request") is not None:
                break
            time.sleep(0.05)
        answered = answer_until_ended(c, run, FULL_DURATION_S - 60)
        code = run.finish(timeout=60)  # no signal: the run ends itself on mission_done (PR-a 8)
    rows = run.rows()
    end = complete(rows, code)
    assert end["reason"] == "mission_done", end["reason"]
    assert [(e["outcome"], e["reason"]) for e in end["results"]][-1:] == [("done", "complete")], end["results"]
    assert end["closing"] == "confirmed"
    claim = events(rows, "recovery_claim")
    assert len(claim) == 1 and claim[0]["status"] == "closed" and not claim[0]["unconfirmed"], claim
    assert end.get("claim_released") is True
    assert opened_seen, "the insert record was never seen open"
    # the insert record durable before the first moving insert DRIVE was written (rows are in record order)
    durable = next(i for i, r in enumerate(rows) if r.get("t") == "recovery_record"
                   and r.get("event") == "insert_durable")
    stages = stage_of_frames(rows)
    first_insert = next(i for i, r in enumerate(rows) if r.get("t") == "frame_written" and r["kind"] == "DRIVE"
                        and stages.get(r["seq"], (None, {}))[0] == "insert" and stages[r["seq"]][1]["speed_mps"] != 0)
    assert durable < first_insert, (durable, first_insert)
    final = rec.read_record(rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME))
    assert final.status == "closed" and final.closed["how"] == "withdrawn", final
    assert {"lifted", "settled", "withdrawn"} <= set(answered), answered
    # every stage on what was written
    by_stage: dict = {}
    for _seq, (ph, q) in stage_of_frames(rows).items():
        by_stage.setdefault(ph, []).append(q)
    for leg in DRIVING:
        assert any(q["speed_mps"] != 0.0 for q in by_stage.get(leg, [])), (leg, sorted(by_stage))
    for st in STANDING:
        assert all(q["speed_mps"] == 0.0 for q in by_stage.get(st, [])), st
    lifts = {st: {round(q["lift_m"], 3) for q in by_stage.get(st, [])} for st in ("lift", "lower")}
    assert len(lifts["lift"]) >= 1 and len(lifts["lower"]) >= 1 and lifts["lift"] != lifts["lower"], lifts
    # the closing's DISARM answered (complete() read closing == confirmed); the withdrawn close asked once
    assert end["closing_disarms"], end
    assert len([e for e in events(rows, "recovery_record") if e.get("event") == "close_asked"
                and e.get("how") == "withdrawn"]) == 1


def test_a_run_stopped_with_its_insert_record_open_leaves_it_for_the_next_claim(mcu_model, tmp_path):
    state = tmp_path / "state"
    closed_record(state)
    paths = rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME)
    out1 = tmp_path / "run1"
    out1.mkdir()
    run = Runner(mcu_model, out1, duration_s=FULL_DURATION_S, extra_args=args_for(state))
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        t_end = time.monotonic() + 180
        while time.monotonic() < t_end and record_status(state) != "open":
            time.sleep(0.05)
        assert record_status(state) == "open", "the insert record never opened"
    held = rec.read_record(paths)
    assert held.status == "open" and held.opened.get("unconfirmed") is not True, held
    # the next run claims the open record and moves nothing
    out2 = tmp_path / "run2"
    out2.mkdir()
    run2 = Runner(mcu_model, out2, duration_s=40, extra_args=args_for(state))
    with session(run2) as c2:
        replies = attempt_submit(c2)
    rows = run2.rows()
    claim = events(rows, "recovery_claim")
    assert len(claim) == 1 and claim[0]["status"] == "open", claim
    assert_restored_and_held(rows, replies)
    assert rec.read_record(paths).status == "open"


@pytest.mark.parametrize("case", ["missing", "broken"])
def test_a_missing_or_broken_record_opens_unconfirmed_and_nothing_moves(mcu_model, tmp_path, case):
    state, out = tmp_path / "state", tmp_path / "run"
    state.mkdir()
    out.mkdir()
    if case == "broken":
        (state / rec.RECORD_NAME).write_text("{not json")
    run = Runner(mcu_model, out, duration_s=40, extra_args=args_for(state))
    with session(run) as c:
        replies = attempt_submit(c)
    rows = run.rows()
    claim = events(rows, "recovery_claim")
    assert len(claim) == 1 and claim[0]["status"] == "open" and claim[0]["unconfirmed"] is True, claim
    assert_restored_and_held(rows, replies)
    after = rec.read_record(rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME))
    assert after.status == "open" and after.opened["previous"] == case, after
    assert end_of(rows)["claim_released"] is True
