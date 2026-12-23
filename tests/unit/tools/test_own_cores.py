"""tools/hwday/own_cores.py: the bridge's two cores (truck 2026-12-23, loop_slow while the camera read)."""
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))
import own_cores as oc  # noqa: E402

REST = oc.ALL - oc.BRIDGE


def proc(root, pid, ppid, args, tids=()):
    p = root / str(pid)
    for t in (pid, *tids):
        (p / "task" / str(t)).mkdir(parents=True)
    (p / "stat").write_text(f"{pid} (a (b) c) S {ppid} 1 1 0")
    (p / "cmdline").write_bytes(b"\0".join(a.encode() for a in args) + b"\0")


@pytest.fixture
def root(tmp_path):
    proc(tmp_path, 1, 0, ["init"])
    proc(tmp_path, 10, 1, ["python", "tools/console_hub.py", "--x", "tools/teleop_bridge.py"])  # the hub only names it
    proc(tmp_path, 20, 10, ["/v/python", "tools/teleop_bridge.py", "--port", "8770"], tids=(21, 22))
    proc(tmp_path, 30, 20, ["/v/python", "/r/tools/goto_drive.py"], tids=(31,))
    proc(tmp_path, 40, 30, ["/v/python", "-c", "worker"])
    proc(tmp_path, 50, 1, ["grep", "-r", "x", "teleop_bridge.py"])
    (tmp_path / "meminfo").write_text("")
    return tmp_path


def test_the_bridge_alone_gets_its_cores_and_its_children_the_others(root):
    at = {t: set(oc.ALL) for t in (1, 10, 20, 21, 22, 30, 31, 40, 50)}
    moved = oc.split(root, put=at.__setitem__, get=at.__getitem__)
    assert moved == {20: oc.BRIDGE, 30: REST, 40: REST}
    assert at[20] == at[21] == at[22] == oc.BRIDGE and at[30] == at[31] == at[40] == REST
    assert at[1] == at[10] == at[50] == oc.ALL
    assert oc.split(root, put=at.__setitem__, get=at.__getitem__) == {}  # nothing left to do


def test_a_child_begun_on_the_bridges_cores_is_moved_off_and_a_placed_one_is_left(root):
    at = {20: oc.BRIDGE, 21: oc.BRIDGE, 22: oc.BRIDGE, 30: oc.BRIDGE, 31: oc.BRIDGE, 40: {5}}
    assert oc.split(root, put=at.__setitem__, get=at.__getitem__) == {30: REST}
    assert at[40] == {5}


def test_a_task_that_ends_or_is_not_ours_is_passed_over(root):
    def put(tid, cores):
        raise PermissionError if tid == 20 else ProcessLookupError

    assert oc.split(root, put=put, get=lambda _: set(oc.ALL)) == {}


def test_another_computer_is_left_alone(monkeypatch):
    monkeypatch.setattr(oc.os, "sched_getaffinity", lambda _: set(range(8)))
    monkeypatch.setattr(oc.os, "sched_setaffinity", lambda *_: pytest.fail("moved"))
    assert oc.keep_off() is False


@pytest.mark.skipif(not oc.ALL <= os.sched_getaffinity(0), reason="fewer than six cores to give")
def test_real_processes(tmp_path):
    """On six cores, as the truck's: this tool's own off the bridge's, a bridge begun since found and moved with its child."""
    bridge = tmp_path / "teleop_bridge.py"
    bridge.write_text("import subprocess,sys\nsubprocess.run([sys.executable,'-c','import time;time.sleep(20)'])\n")
    code = f"""
import os, sys, time
sys.path.insert(0, {str(REPO / 'tools' / 'hwday')!r})
import own_cores as oc, subprocess
os.sched_setaffinity(0, oc.ALL)
b = subprocess.Popen([sys.executable, {str(bridge)!r}])
time.sleep(1.5)
assert oc.keep_off() and os.sched_getaffinity(0) == oc.ALL - oc.BRIDGE
moved = oc.split()
try:
    assert moved.get(b.pid) == oc.BRIDGE and os.sched_getaffinity(b.pid) == oc.BRIDGE, moved
    assert sorted(map(sorted, moved.values())) == [[0, 3, 4, 5], [1, 2]], moved
finally:
    subprocess.run(["pkill", "-P", str(b.pid)]); b.kill()
"""
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr
