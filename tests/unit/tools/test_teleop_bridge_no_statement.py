"""The teleop bridge starts with no operator statement (lead assignment 2026-12-07, the user's 2026-11-30 principle: no
formal check gates, no confirmation steps): the default run opens on the empty-fork picture, the three things the
operator used to state are guidance on the console and an "assumed, not stated" line in the record header, and the
recovery record is read by the bridge itself -- an open or unreadable one is warned about, shown and recorded, never a
refusal."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import teleop_bridge as tb  # noqa: E402
from forklift_core.live import real_teleop as rt  # noqa: E402
from forklift_core.live import recovery_record as rr  # noqa: E402

OPEN = {"schema": 1, "status": "open", "generation": "run-7", "recovery_id": "ab" * 16,
        "opened": {"time_unix": 1.0, "reason": "insert", "unconfirmed": False}, "closed": None, "grant": None}
CLOSED = {"schema": 1, "status": "closed", "generation": "run-8", "recovery_id": None, "opened": None,
          "closed": {"time_unix": 2.0, "how": "field_recovery", "by": "operator"}, "grant": None}


def _capture(monkeypatch):
    made = []
    orig = tb.Bridge.__init__

    def init(self, *a, **k):
        orig(self, *a, **k)
        made.append(self)

    monkeypatch.setattr(tb.Bridge, "__init__", init)
    return made


def _run(tmp_path, monkeypatch, *extra, record=None):
    """One short session on a device of this test's own (an empty regular file: EOF, nothing answers) with the
    recovery record in this test's own state directory; ``record``: the record file's text (None: no file)."""
    state = tmp_path / "state"
    state.mkdir()
    monkeypatch.setenv(rr.STATE_DIR_ENV, str(state))
    if record is not None:
        (state / rr.RECORD_NAME).write_text(record)
    dev = tmp_path / "dev"
    dev.touch()
    rec = tmp_path / "run.jsonl"
    code = tb.main(["--device", str(dev), "--port", "0", "--record", str(rec), "--duration-s", "0.2", *extra])
    return code, [json.loads(x) for x in rec.read_text().splitlines()], state


def test_a_default_start_runs_on_the_empty_fork_picture_with_no_statement(tmp_path, monkeypatch, capsys):
    made = _capture(monkeypatch)
    code, rows, state = _run(tmp_path, monkeypatch)
    err = capsys.readouterr().err
    assert code == 0 and "stays closed" not in err and "until confirmed" not in err
    b = made[0]
    assert b.safety == rt.bench_safety() and rt.real_auto_refusal(b.safety) is None
    assert rt.enforce_real(b.safety).get("teleop_refused") is None  # the policy opens: nothing unknown
    assert rows[0]["t"] == "header"
    assert rows[0]["start"] == {"operator_statement": None, "assumed": ["empty_forks", "forks_clear", "lift_low"],
                                "recovery_record": {"status": "missing"}}
    assert rt.START_GUIDANCE_TEXT in b.notes(0)
    assert not any("복구 기록" in n for n in b.notes(0))  # no record file: nothing to warn about
    assert sorted(p.name for p in state.iterdir()) == []  # a read only: no lock file, no record made


def test_the_old_statement_flags_are_still_taken_and_change_nothing(tmp_path, monkeypatch):
    made = _capture(monkeypatch)
    code, rows, _ = _run(tmp_path, monkeypatch, "--empty-forks", "--forks-clear", "--lift-low",
                         "--no-open-recovery")
    assert code == 0 and made[0].safety == rt.bench_safety()
    assert rows[0]["start"]["operator_statement"] is None


def test_an_open_recovery_record_is_warned_shown_and_recorded_but_does_not_block(tmp_path, monkeypatch, capsys):
    made = _capture(monkeypatch)
    code, rows, state = _run(tmp_path, monkeypatch, record=json.dumps(OPEN))
    err = capsys.readouterr().err
    assert code == 0 and "open recovery record" in err and "ab" * 4 in err
    b = made[0]
    assert b.safety == rt.bench_safety()  # not a refusal: the picture is the same
    got = rows[0]["start"]["recovery_record"]
    assert got == {"status": "open", "recovery_id": "ab" * 16, "generation": "run-7", "reason": "insert",
                   "opened_unix": 1.0}
    note = [n for n in b.notes(0) if "복구 기록" in n]
    assert len(note) == 1 and "insert" in note[0] and "막지 않고" in note[0]
    assert json.loads((state / rr.RECORD_NAME).read_text()) == OPEN  # read, never written


def test_an_unreadable_recovery_record_is_warned_and_shown_but_does_not_block(tmp_path, monkeypatch, capsys):
    made = _capture(monkeypatch)
    code, rows, _ = _run(tmp_path, monkeypatch, record="{not json")
    err = capsys.readouterr().err
    assert code == 0 and "recovery record cannot be read" in err
    got = rows[0]["start"]["recovery_record"]
    assert got["status"] == "broken" and got["error"].startswith("not JSON")
    assert any("복구 기록을 읽을 수 없었습니다" in n for n in made[0].notes(0))


def test_a_closed_recovery_record_is_recorded_without_a_warning(tmp_path, monkeypatch, capsys):
    made = _capture(monkeypatch)
    code, rows, _ = _run(tmp_path, monkeypatch, record=json.dumps(CLOSED))
    assert code == 0 and "recovery record" not in capsys.readouterr().err
    assert rows[0]["start"]["recovery_record"] == {"status": "closed", "generation": "run-8"}
    assert not any("복구 기록" in n for n in made[0].notes(0))


def test_sigterm_ends_the_session_at_a_cycle_and_closes_the_record(tmp_path):
    """The service manager's stop (systemctl stop, the console switch) ends the session the way its end does: exit 0
    and the record's footer written -- not a kill mid-frame."""
    import os
    import signal
    import subprocess
    import sys
    import time
    from pathlib import Path

    repo = Path(tb.__file__).resolve().parents[1]
    dev = tmp_path / "dev"
    dev.touch()
    rec = tmp_path / "run.jsonl"
    env = {**os.environ, rr.STATE_DIR_ENV: str(tmp_path / "state"),
           "PYTHONPATH": os.pathsep.join([str(repo / "src"), str(repo), str(repo / "tools")])}
    p = subprocess.Popen([sys.executable, str(repo / "tools" / "teleop_bridge.py"), "--device", str(dev), "--port",
                          "0", "--record", str(rec)], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                         text=True)
    try:
        deadline = time.monotonic() + 60
        line = ""
        while '"console"' not in line and time.monotonic() < deadline and p.poll() is None:
            line = p.stdout.readline()
        assert '"console"' in line, p.stderr.read() if p.poll() is not None else "no console line"
        time.sleep(0.3)  # some cycles
        p.send_signal(signal.SIGTERM)
        assert p.wait(timeout=20) == 0
    finally:
        if p.poll() is None:
            p.kill()
            p.wait()
        p.stdout.close()
        p.stderr.close()
    rows = [json.loads(x) for x in rec.read_text().splitlines()]
    assert rows[0]["t"] == "header" and rows[-1]["t"] == "footer" and any("t" not in r for r in rows)


def test_sigterm_is_a_stop_request_from_before_the_record_until_after_its_close(tmp_path, monkeypatch):
    """Codex teleop r1 P2-1: a stop between the record's creation and the loop, or during the close, must not kill the
    process mid-way (no footer, no DISARM)."""
    import signal

    seen = []
    real = tb.RecordWriter

    class Seeing(real):
        def __init__(self, *a, **k):
            seen.append(("open", signal.getsignal(signal.SIGTERM)))
            super().__init__(*a, **k)

        def close(self, *a, **k):
            seen.append(("close", signal.getsignal(signal.SIGTERM)))
            return super().close(*a, **k)

    monkeypatch.setattr(tb, "RecordWriter", Seeing)
    before = signal.getsignal(signal.SIGTERM)
    code, rows, _ = _run(tmp_path, monkeypatch)
    assert code == 0 and [w for w, _h in seen] == ["open", "close"]
    assert all(h not in (signal.SIG_DFL, before) for _w, h in seen)
    assert signal.getsignal(signal.SIGTERM) == before and rows[-1]["t"] == "footer"


def test_the_loop_ends_at_a_cycle_boundary_when_asked():
    class B:
        overruns = 0
        n = 0

        def cycle(self, now):
            self.n += 1

    b = B()
    t = iter(range(0, 10**12, 1_000_000))
    got = tb.run(b, duration_s=None, clock=lambda: next(t), sleep=lambda s: None, stop=lambda: b.n >= 3)
    assert b.n == 3 and len(got) == 3


def test_the_rotation_waits_for_the_truck_not_armed():
    """Codex teleop r2 P2: the boot service's record rotation never ends a drive -- past rotate_s the loop goes on
    while armed and ends at the first cycle it is not."""
    class B:
        overruns = 0
        n = 0

        def cycle(self, now):
            self.n += 1

    b = B()
    t = iter(range(0, 10**12, 20_000_000))  # 20 ms a cycle
    armed_until = 10
    got = tb.run(b, duration_s=None, clock=lambda: next(t), sleep=lambda s: None, rotate_s=0.05,
                 idle=lambda: b.n >= armed_until)
    assert b.n == armed_until and len(got) == armed_until


def test_the_record_pauses_below_the_free_space_floor_and_the_session_goes_on(tmp_path, capsys):
    """Codex teleop r4 P2: checked once a second; below the floor one record_paused row, then no more rows, a console
    note and a terminal warning -- the cycles go on."""
    import io

    from forklift_core.plant.record_writer import InlineRecord

    class NoDevice:
        def receive(self, host, now_ns):
            return []

        def transmit(self, host, now_ns):
            return []

    sink = io.StringIO()
    free = {"b": 30 * 2**30}
    import threading
    import time

    looked = threading.Event()

    def disk_free(d):
        looked.set()
        return free["b"]

    b = tb.Bridge(NoDevice(), safety_watch=False, record=InlineRecord(sink), record_min_free_b=20 * 2**30,
                  record_dir=str(tmp_path), disk_free=disk_free, disk_period_s=0.01)
    assert looked.wait(5)
    for i in range(20):
        b.cycle(i * 20_000_000)
    assert not b.record_paused and b.record is not None
    free["b"] = 19 * 2**30
    deadline = time.monotonic() + 5
    i = 20
    while not b.record_paused and time.monotonic() < deadline:
        b.cycle(i * 20_000_000)
        i += 1
        time.sleep(0.005)
    assert b.record_paused and b.record is None
    for _ in range(5):
        b.cycle(i * 20_000_000)
        i += 1
    rows = [json.loads(x) for x in sink.getvalue().splitlines()]
    paused = [i for i, r in enumerate(rows) if r.get("t") == "record_paused"]
    assert len(paused) == 1 and paused[0] == len(rows) - 1 and rows[-1]["floor_b"] == 20 * 2**30
    assert "record pauses" in capsys.readouterr().err
    assert any("기록 일시 중지" in n for n in b.notes(i * 20_000_000))


def test_a_slow_disk_query_never_holds_the_control_cycle(tmp_path):
    """Codex teleop r5 P2: a disk query that hangs (here 0.5 s) delays no cycle -- it runs on the watcher's thread."""
    import io
    import time

    from forklift_core.plant.record_writer import InlineRecord

    class NoDevice:
        def receive(self, host, now_ns):
            return []

        def transmit(self, host, now_ns):
            return []

    def slow(d):
        time.sleep(0.5)
        return 30 * 2**30

    b = tb.Bridge(NoDevice(), safety_watch=False, record=InlineRecord(io.StringIO()), record_min_free_b=20 * 2**30,
                  record_dir=str(tmp_path), disk_free=slow, disk_period_s=0.001)
    worst = 0.0
    for i in range(30):
        t0 = time.monotonic()
        b.cycle(i * 20_000_000)
        worst = max(worst, time.monotonic() - t0)
    assert worst < 0.2, worst


def test_the_rotation_moment_is_not_while_the_mcu_brakes():
    """Codex teleop r3/r4 P2: ARMED or STOPPING on the board holds the rotation; DISARMED, FAULT, ESTOP or no STATE
    let it happen (the arbiter not armed)."""
    from types import SimpleNamespace

    from forklift_core.mcu_link.messages import Mode

    def br(mode, armed=False):
        return SimpleNamespace(arbiter=SimpleNamespace(armed=armed),
                               host=SimpleNamespace(state=None if mode is None else SimpleNamespace(mode=mode)))

    assert [tb.rotation_idle(br(m)) for m in (Mode.ARMED, Mode.STOPPING)] == [False, False]
    assert all(tb.rotation_idle(br(m)) for m in (Mode.DISARMED, Mode.FAULT, Mode.ESTOP, None))
    assert not tb.rotation_idle(br(Mode.DISARMED, armed=True))


def test_without_a_record_the_console_says_the_warning_is_only_in_the_terminal_log():
    """Codex teleop r2 P3."""
    rec = rr.RecoveryRecord(status="open", generation="g", recovery_id="ab" * 16,
                            opened={"time_unix": 1.0, "reason": "insert", "unconfirmed": False})
    assert "기록됨" in tb.recovery_start(rec)[2]
    note = tb.recovery_start(rec, recorded=False)[2]
    assert "터미널 로그에만" in note and "기록됨" not in note


def test_the_peek_never_takes_the_state_lock(tmp_path):
    """The bridge's read is a look for the console: a lock another executor holds does not delay or stop it."""
    paths = rr.RecordPaths(record=tmp_path / rr.RECORD_NAME, lock=tmp_path / rr.LOCK_NAME)
    (tmp_path / rr.RECORD_NAME).write_text(json.dumps(OPEN))
    with rr.state_lock(paths):
        assert rr.peek_record(paths).status == "open"
    assert rr.peek_record(rr.RecordPaths(record=tmp_path / "none" / rr.RECORD_NAME,
                                         lock=tmp_path / "none" / rr.LOCK_NAME)).status == "missing"
    assert not (tmp_path / "none").exists()
