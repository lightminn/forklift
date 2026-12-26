"""tools/hwday/ahead.py under pallet_round.py: the next stage's program is started before its turn and touches nothing until then."""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
HWDAY = REPO / "tools" / "hwday"
sys.path.insert(0, str(HWDAY))
import pallet_round as pr  # noqa: E402

STAGE = '''
import json, os, sys, time
print(json.dumps({"argv": sys.argv, "me": os.environ.get("HWDAY_ME"), "name": __name__, "path0": sys.path[0], "comm": open("/proc/self/comm").read().strip(), "stdin": os.fstat(0).st_ino,
                  "had": "forklift_core.plant.real_vehicle" in sys.modules}), file=open(sys.argv[1], "w"))
if "--wait" in sys.argv:
    time.sleep(60)
sys.exit(int(sys.argv[2]))
'''


def gone(pid, within=5.0):
    end = time.monotonic() + within
    while time.monotonic() < end:
        try:
            if Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] == "Z":
                return True
        except OSError:
            return True
        time.sleep(0.02)
    return False


def loaded(p, within=30.0):
    """The one that waits has done its imports: it sleeps in the read of its pipe."""
    end, was = time.monotonic() + within, None
    while time.monotonic() < end:
        now = Path(f"/proc/{p.pid}/stat").read_text().rsplit(")", 1)[1].split()
        if now[0] == "S" and now[11:13] == was and float(now[11]) > 5:  # asleep, and no time of a core used since the last look
            return
        was = now[11:13]
        time.sleep(0.3)
    raise AssertionError("it never waited")


@pytest.fixture
def ahead():
    a = pr.Ahead(REPO)
    yield a
    a.close()


def test_a_stage_runs_as_it_did_and_the_next_one_is_there_before_it_ends(ahead, tmp_path):
    (tmp_path / "stage.py").write_text(STAGE)
    seen = []
    for code in (0, 3):  # and once more after one that is begun again
        waits = ahead.p
        loaded(waits)
        assert ahead([str(tmp_path / "stage.py"), str(tmp_path / "out"), str(code), "--counted"]) == code
        got = json.loads((tmp_path / "out").read_text())
        assert got["argv"] == [str(tmp_path / "stage.py"), str(tmp_path / "out"), str(code), "--counted"]
        assert (got["me"], got["name"], got["path0"]) == (f"hwday-round-{os.getpid()}", "__main__", str(HWDAY))
        assert got["had"] and got["stdin"] == os.fstat(0).st_ino and got["comm"] == "stage.py"
        assert waits.returncode == code and ahead.p.pid != waits.pid and waits.pid not in seen
        seen.append(waits.pid)


def test_while_it_waits_it_has_no_connection_and_no_file_open_and_is_one_process(ahead):
    loaded(ahead.p)
    fds = [os.readlink(f) for f in Path(f"/proc/{ahead.p.pid}/fd").iterdir() if int(f.name) > 2]
    assert len(fds) == 1 and fds[0].startswith("pipe:"), fds
    kids = [t.read_text() for t in Path(f"/proc/{ahead.p.pid}/task").glob("*/children")]
    assert "".join(kids).strip() == ""


def test_the_one_that_waits_ends_with_the_round_however_that_ends(tmp_path):
    (tmp_path / "stage.py").write_text(STAGE)
    code = (f"import sys; sys.path.insert(0, {str(HWDAY)!r}); import pallet_round as pr; a = pr.Ahead({str(REPO)!r}); print(a.p.pid, flush=True)\n"
            f"p = a.start([{str(tmp_path / 'stage.py')!r}, {str(tmp_path / 'out')!r}, '0', '--wait']); a.next(); print(a.p.pid, p.pid, flush=True); p.wait()")
    for how in (signal.SIGKILL, signal.SIGTERM):
        me = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, text=True)
        me.stdout.readline()
        waits, runs = map(int, me.stdout.readline().split())
        me.send_signal(how)
        me.wait()
        me.stdout.close()
        assert gone(waits, 10.0)
        os.kill(runs, signal.SIGKILL)  # the stage itself lives on, as before: the round's own handlers hand a kill on to it


def test_one_that_died_is_started_anew(ahead, tmp_path):
    (tmp_path / "stage.py").write_text(STAGE)
    os.kill(ahead.p.pid, signal.SIGKILL)
    ahead.p.wait()
    assert ahead([str(tmp_path / "stage.py"), str(tmp_path / "out"), "0"]) == 0
    assert not json.loads((tmp_path / "out").read_text())["had"] and ahead.p.poll() is None


def test_no_program_can_be_started_ahead_and_the_stage_goes_on(ahead, tmp_path, monkeypatch):
    (tmp_path / "stage.py").write_text(STAGE)

    def none():
        raise OSError(24, "Too many open files")

    with monkeypatch.context() as m:
        m.setattr(pr.os, "pipe", none)
        assert ahead([str(tmp_path / "stage.py"), str(tmp_path / "out"), "3"]) == 3
        assert ahead.p is None
    assert ahead([str(tmp_path / "stage.py"), str(tmp_path / "out"), "0"]) == 0 and ahead.p.poll() is None


def test_a_kill_reaches_the_stage_from_its_first_moment(ahead, tmp_path):
    """The round is killed while it starts the program after this one: the stage, told already, is not left driving."""
    (tmp_path / "stage.py").write_text(STAGE)
    ran, was = [], (ahead.start, ahead.next)
    ahead.start = lambda cmd: ran.append(was[0](cmd)) or ran[0]
    ahead.next = lambda: (os.kill(os.getpid(), signal.SIGTERM), was[1]())
    assert ahead([str(tmp_path / "stage.py"), str(tmp_path / "out"), "0", "--wait"]) == -signal.SIGTERM
    assert ran[0].returncode == -signal.SIGTERM and ahead.p.poll() is None


def test_a_round_that_is_over_or_stopped_leaves_none_and_as_before_starts_none(tmp_path, monkeypatch, capsys):
    made, ends = [], iter((0, 130, 0))

    class Mine(pr.Ahead):
        def next(self):
            super().next()
            made.append(self.p)

        def __call__(self, cmd):
            return next(ends)

    monkeypatch.setattr(pr, "Ahead", Mine)
    monkeypatch.setattr(pr, "console_there", lambda port: True)
    monkeypatch.setattr(pr, "count", lambda: None)
    monkeypatch.setenv("HWDAY_AS_BEFORE", "")
    argv = ["start", "--pallet", "2", "0", "0", "--drop", "1", "1", "90", "--looks", str(tmp_path), "--repo", str(REPO)]
    assert pr.main(argv) == 130 and len(made) == 1 and made[0].returncode == 0
    (tmp_path / "as_before").touch()
    monkeypatch.setattr(pr, "child", lambda cmd: 130)
    assert pr.main(argv) == 130 and len(made) == 1 and os.environ["HWDAY_AS_BEFORE"] == "1"
    assert "as_before" in capsys.readouterr().out
