"""The drive-to-spot client is started again when it ends while the console runs (tools/teleop_bridge.GotoChild)."""
from __future__ import annotations

import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path[:0] = [str(Path(__file__).resolve().parents[3] / "tools")]
import teleop_bridge as tb  # noqa: E402

LIVES = "import os, sys, time\nopen(sys.argv[sys.argv.index('--report') + 1], 'w').write(os.environ['FORKLIFT_GOTO_TOKEN'])\ntime.sleep(60)\n"


@pytest.fixture
def started(tmp_path, monkeypatch):
    kept = []

    def make(script):
        path = tmp_path / "client.py"
        path.write_text(script)
        monkeypatch.setattr(tb, "GOTO_DRIVE", path)
        monkeypatch.setattr(tb.GotoChild, "AGAIN_S", 0.05)
        monkeypatch.setattr(tb.GotoChild, "AGAIN_MAX_S", 0.2)
        rows = []
        args = SimpleNamespace(record=str(tmp_path / "teleop.jsonl"), drive_map=str(tmp_path / "map" / "drive_map.json"))
        goto = SimpleNamespace(child_gone=None)
        kept.append(tb.GotoChild(args, 1234, "word", SimpleNamespace(put_row=rows.append), goto))
        return kept[-1], rows

    yield make
    for c in kept:
        c.stop()


def until(what, limit_s=15.0):
    end = time.monotonic() + limit_s
    while not what():
        assert time.monotonic() < end
        time.sleep(0.02)


def test_a_client_that_ends_is_started_again_and_each_keeps_its_report(started, tmp_path):
    child, rows = started(LIVES)
    first = tmp_path / "goto_drive.json"
    until(lambda: first.exists() and first.read_text() == "word")
    was = child.proc.pid
    child.proc.kill()
    until(lambda: (tmp_path / "goto_drive_2.json").exists())
    assert child.proc.pid != was and child.proc.poll() is None and first.exists()
    assert [("pid" in r, "ended" in r) for r in rows] == [(True, False), (False, True), (True, False)]


def test_one_that_always_ends_is_tried_on_with_longer_waits(started):
    child, rows = started("import sys\nif '_2' in sys.argv[sys.argv.index('--report') + 1]:\n"
                          "    open(sys.argv[sys.argv.index('--report') + 1][:-5] + '.end', 'w').write('OSError: <map>')\nraise SystemExit(3)\n")
    until(lambda: child.n >= 5)
    waits = [r["again_s"] for r in rows if "ended" in r]
    assert [r["why"] for r in rows if "ended" in r][:3] == ["종료 코드 3", "OSError:  map ", "종료 코드 3"]
    assert child.goto.child_gone["times"] >= 4 and child.goto.child_gone["why"] == "종료 코드 3"  # the page's
    assert waits[:3] == [0.1, 0.2, 0.2] and {r["ended"] for r in rows if "ended" in r} == {3}


def test_none_is_started_after_the_console_ended_it(started):
    child, _ = started(LIVES)
    child.stop()
    n = child.n
    time.sleep(0.5)
    assert child.n == n and child.proc.poll() is not None
    again, _ = started("raise SystemExit(3)\n")  # stopped while it waits for the next start
    again.AGAIN_S = 5.0
    again.stop()
    n = again.n
    time.sleep(0.5)
    assert again.n == n and again.proc.poll() is not None
