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
import subprocess
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
from test_real_run_hil import (  # noqa: E402,F401 -- mcu_model is the module's fixture
    Console, Runner, complete, end_of, events, explained, frame_purpose, mcu_model, model_complete, start_s10)

from forklift_core.live import recovery_record as rec  # noqa: E402

FULL_DURATION_S = 900  # the HIL run's own deadline: the full transport's legs at HIL speed fit well inside
DRIVING = ("extract", "transport", "withdraw", "return_home")
STANDING = ("lift", "lower", "settle", "home_settle")


@contextlib.contextmanager
def session(run: Runner):
    """The console on the runner, and the runner and its MCU model always reclaimed whatever fails (Codex rounds 24-26
    P2): the console's close may fail or time out; the runner is signalled and, failing that, killed; the model is
    checked and ended whether the runner ended first or not; the runner's pipes closed."""
    c = None
    try:
        c = Console(run.port)
        yield c
    finally:
        if c is not None:
            with contextlib.suppress(Exception):
                c.close()
        try:
            if run.proc.returncode is None:  # not reaped by the test itself
                try:
                    run.finish(signal.SIGTERM, timeout=30)  # communicate: its output drained while it ends
                except Exception:  # noqa: BLE001 -- a runner that will not end is killed
                    with contextlib.suppress(Exception):
                        run.proc.kill()
                        run.proc.wait(10)
        finally:
            kill_model_of(run)  # independent of the runner's end: a model may outlive it
        for pipe in (run.proc.stdout, run.proc.stderr):
            with contextlib.suppress(Exception):
                pipe.close()


def _pidfd_open(pid: int) -> int:
    import os

    if hasattr(os, "pidfd_open"):
        return os.pidfd_open(pid)
    import ctypes

    libc = ctypes.CDLL(None, use_errno=True)
    fd = libc.syscall(434, int(pid), 0)  # pidfd_open: one number on every architecture (Linux 5.3)
    if fd < 0:
        raise OSError(ctypes.get_errno(), "pidfd_open")
    return fd


def _pidfd_signal(pidfd: int, sig: int) -> None:
    if hasattr(signal, "pidfd_send_signal"):
        signal.pidfd_send_signal(pidfd, sig)
        return
    import ctypes

    libc = ctypes.CDLL(None, use_errno=True)
    if libc.syscall(424, int(pidfd), int(sig), None, 0) < 0:  # pidfd_send_signal (Linux 5.1)
        raise OSError(ctypes.get_errno(), "pidfd_send_signal")


def kill_model_of(run: Runner) -> bool:
    """This run's MCU model, ended if it still runs: its pid from the run's own head row, held by a pidfd; the process
    must be the model binary the head names with ``--accept-log <this run's accept.log>`` -- read between two liveness
    checks on the pidfd (a live process's pid is never reused) -- and is signalled through the pidfd. True when it was
    ended here (Codex round 26 P2: a log path alone also names a reader of that log)."""
    import os

    try:  # the head row only: a later row cut by a killed runner must not hide it (Codex round 27 P2)
        with open(run.out / "run.jsonl", encoding="utf-8") as f:
            head = json.loads(f.readline())
        if head.get("t") != "head":
            return False
        pid, model = int(head["model_pid"]), Path(head["model"]).resolve()
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return False
    try:
        pidfd = _pidfd_open(pid)
    except OSError:  # gone already
        return False
    try:
        _pidfd_signal(pidfd, 0)
        exe = Path(os.readlink(f"/proc/{pid}/exe")).resolve()
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            argv = f.read().split(b"\0")
        _pidfd_signal(pidfd, 0)  # still the same live process: what was read was its own
        mark = str(run.out / "accept.log").encode()
        pairs = list(zip(argv, argv[1:]))
        if exe != model or (b"--accept-log", mark) not in pairs:
            return False
        _pidfd_signal(pidfd, signal.SIGKILL)
        return True
    except OSError:  # it ended meanwhile
        return False
    finally:
        os.close(pidfd)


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
    return ["--recovery-state", str(state)]  # PR-c2 C6: no mode flag -- the full transport is the default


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
            if r["t"] == "reject" and r.get("reason") in ("stale_operator_request", "no_operator_request"):
                # the runner dropped that request between the status and the answer (ws1 job 25810: no request open
                # any more by the time the answer came): wait for the next one; the run's outcome is judged after
                continue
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


def transport_story(rows) -> str:
    """The full transport's own account for a failed judgement: the mission stages in their order, the results, the
    permit's first latch, the warnings by kind and the end row's reason -- the rows themselves stay on the node."""
    phases = []
    for r in events(rows, "tick"):
        if not phases or phases[-1] != r.get("phase"):
            phases.append(r.get("phase"))
    latched = next((p for p in events(rows, "permit") if p.get("event") == "latched"), None)
    warns = {}
    for w in events(rows, "warning"):
        warns[w.get("kind")] = warns.get(w.get("kind"), 0) + 1
    ends = events(rows, "end")
    end = ends[-1] if ends else {}
    return (f"phases {phases[-12:]}; results {end.get('results')}; latch "
            f"{None if latched is None else (latched.get('reason'), latched.get('phase'))}; warnings {warns}; "
            f"end {end.get('reason')} closing {end.get('closing')} model_exit {end.get('model_exit')}")


def test_the_full_transport_runs_to_complete_with_its_record_closed_as_withdrawn(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, extra_args=args_for(state), mode="default")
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
        try:
            code = run.finish(timeout=60)  # no signal: the run ends itself on mission_done (PR-a 8)
        except subprocess.TimeoutExpired:  # latched and waiting (a FAULT's DISARM never reads DISARMED): judged
            code = run.finish(signal.SIGTERM, timeout=30)  # after a signal, so the message tells the story
    rows = run.rows()
    try:
        judge_full(rows, code, state, opened_seen, answered)
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc


def judge_full(rows, code, state, opened_seen, answered) -> None:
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
    run = Runner(mcu_model, out1, duration_s=FULL_DURATION_S, extra_args=args_for(state), mode="default")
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
    run2 = Runner(mcu_model, out2, duration_s=40, extra_args=args_for(state), mode="default")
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
    run = Runner(mcu_model, out, duration_s=40, extra_args=args_for(state), mode="default")
    with session(run) as c:
        replies = attempt_submit(c)
    rows = run.rows()
    claim = events(rows, "recovery_claim")
    assert len(claim) == 1 and claim[0]["status"] == "open" and claim[0]["unconfirmed"] is True, claim
    assert_restored_and_held(rows, replies)
    after = rec.read_record(rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME))
    assert after.status == "open" and after.opened["previous"] == case, after
    assert end_of(rows)["claim_released"] is True


def test_the_layer_files_inside_free_value_runs_the_full_transport(mcu_model, tmp_path):
    """PR-c1 C5 (Cx2-P2-2): ``--layer-file-inside-free`` keeps the synthetic HIL run on the layer file's value -- the
    assembled grid frees nothing inside the body (the file has no 4b mapping, so no per-scan gate either) -- and one
    full transport runs on it and is recorded (plan: "runs one full transport and records it").

    #23 (docs/plans/2026-12-07-real-return-progress.md): ws1 jobs 25551/25688/25691/25693 delivered the pallet and
    then ended the return on ``obstacle_no_progress`` 34-47 s after a stop replan (the watch kept the old path's
    baseline), 25657 on the tracking timeout. On the real core neither judgement ends a return now (C2) and the watch
    restarts on every installed tracker (C1), so the test holds the completion: the delivery with its ``withdrawn``
    answer taken, the record closed ``withdrawn``, ``mission_done``, no progress judgement ending anything, and no
    ``progress_stalled`` within 60 s after a stop replan's install (C1 in the run; its proof is the unit test). A run
    that still reaches its own deadline in the return is the C3 handoff and is judged as one (its snapshot), printed
    as a finding for plan 8.1. The process's deadline (900 s) is well past the recorded completes (443-632 s) and the
    waits below outlast it."""
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S,
                 extra_args=[*args_for(state), "--layer-file-inside-free"], mode="default")
    code, forced = None, False
    # one outer limit for the answers and the process (Codex #23 impl round 1 P2-2): the run's own deadline counts
    # from its session start (after the preparation), its closing then needs its seconds -- the test never signals the
    # run before that; a forced end after it is a failure of its own
    outer = time.monotonic() + FULL_DURATION_S + 180
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        answered = answer_until_ended(c, run, outer - time.monotonic())
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            forced = True
            code = run.finish(signal.SIGTERM, timeout=30)
    assert not forced, "the run did not end by itself within its own deadline and closing"
    rows = run.rows()
    cfg = events(rows, "inside_free_config")
    assert cfg == [{"t": "inside_free_config", "grid": False, "per_scan_gate": False, "keep_file": True}], cfg
    story = f"{transport_story(rows)}; runner exit {code}"
    print(f"-- the transport on the layer file's value: {story}")
    assert {"lifted", "settled", "withdrawn"} <= set(answered), (answered, story)  # delivered and withdrawn
    final = rec.read_record(rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME))
    assert final.status == "closed" and final.closed["how"] == "withdrawn", (final, story)
    end = end_of(rows)
    assert end["record_incomplete"] is None, f"inconclusive: host record {end['record_incomplete']}"
    model_complete(end)
    assert end.get("closing") == "confirmed", story
    assert end.get("claim_released") is True, story
    text = json.dumps(rows)
    assert "obstacle_no_progress" not in text and "Tracking timeout" not in text, story  # no progress judgement ended it
    results = end.get("results") or []
    if end["reason"] == "deadline_before_done":
        # C3 (lead 2026-12-07 6.1): the return ran into the run's deadline after the delivery (1 of 6 HIL runs on
        # 2026-12-07; the slow return is plan 8.1). That end is the designed handoff, not a progress judgement: the
        # snapshot must show a clean deadline in a running return after ``withdrawn``, no latch and no STOP queued in
        # the mission -- what the console's teleop finish reads. Anything else fails below.
        snap = end.get("end_snapshot") or {}
        assert (snap.get("cause"), snap.get("phase"), snap.get("status")) == ("deadline", "return_home", "running"), \
            (snap, story)
        assert snap.get("withdrawn") is True and snap.get("emergency_queued") is False and code == 1, \
            (snap, code, story)
        # the run's stop_reason finds the deadline first (the closing's latch, reason "deadline", comes after the
        # snapshot: the handoff) unless the send boundary met it inside the tick before (its latch names
        # "run_deadline": the field recovery, by design) -- any other latch in the mission fails
        first = next((p for p in events(rows, "permit") if p.get("event") == "latched"), {})
        assert snap.get("latched_in_mission") is False or "run_deadline" in str(first.get("reason")), \
            (snap, first, story)
        print(f"-- FINDING (plan 8.1): the return reached the run's deadline; stall warnings {end.get('stall_warnings')}")
    else:
        last = results[-1] if results else {}
        assert (last.get("outcome"), last.get("reason")) == ("done", "complete"), story
        assert code == 0 and end["reason"] == "mission_done", story
    stalls = [w for w in events(rows, "warning") if w.get("kind") == "progress_stalled"]
    for r_ in results:
        for sr in r_.get("stop_replans") or []:
            if sr.get("status") != "success":
                continue
            near = [w for w in stalls if w.get("mission_id") == r_.get("mission_id") and w.get("phase") == sr.get("phase")
                    and 0.0 <= float(w["time_s"]) - float(sr["taken_s"]) < 60.0]
            assert not near, (sr, near, story)  # the new path's own baseline (C1)
