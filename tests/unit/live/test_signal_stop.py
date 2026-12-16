"""live/signal_stop.py: a signal in the middle of the wait ends it, whatever the main thread was doing."""

from __future__ import annotations

import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from forklift_core.live.signal_stop import SignalStop

TOOLS = Path(__file__).resolve().parents[3] / "tools"


def test_it_waits_and_tells_like_an_event():
    s = SignalStop()
    t0 = time.monotonic()
    assert s.wait(0.12) is False and 0.12 <= time.monotonic() - t0 < 1.0
    assert s.wait(0) is False and s.wait(-1) is False and not s.is_set()
    threading.Timer(0.05, s.set).start()
    assert s.wait() is True and s.is_set() and s.wait(10) is True


LOOP = """
import signal, sys, time
from threading import Event
from forklift_core.live.signal_stop import SignalStop
kind = {"flag": SignalStop, "event": Event}[sys.argv[1]]
now = [None]
signal.signal(signal.SIGALRM, lambda *_: now[0].set())
for k in range(3000):
    now[0] = s = kind()
    signal.setitimer(signal.ITIMER_REAL, 1e-4 + k % 50 * 1e-6)
    while not s.is_set():
        s.wait(1e-5)
"""


@pytest.mark.parametrize("kind, ends", [("flag", True), ("event", False)])
def test_a_handler_never_waits_for_the_thread_it_interrupted(kind, ends):
    """3000 timer signals, each into a run of short waits: ``threading.Event`` hangs within a few dozen."""
    argv = [sys.executable, "-c", LOOP, kind]
    if ends:
        assert subprocess.run(argv, timeout=60).returncode == 0
    else:
        with pytest.raises(subprocess.TimeoutExpired):
            subprocess.run(argv, timeout=5)


def test_a_signal_ends_the_wait_at_once():
    """The closing's DISARM goes out then, not at the next tick (Codex signal-stop rounds 1-2 P2): 4 ms into a 20 ms
    wait, back within 10 ms (a sleep took the 16 ms left)."""
    at, late = [], []
    now = [None]
    old = signal.signal(signal.SIGALRM, lambda *_: (at.append(time.monotonic()), now[0].set()))
    try:
        for _ in range(9):
            now[0] = s = SignalStop()
            signal.setitimer(signal.ITIMER_REAL, 0.004)
            assert s.wait(0.02) is True
            late.append(time.monotonic() - at[-1])
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, old)
    assert sorted(late)[4] < 0.010, late


@pytest.mark.parametrize("tool", ["real_autonomy.py", "real_slam_bridge.py"])
def test_the_truck_s_tools_stop_by_it(tool):
    text = (TOOLS / tool).read_text()
    assert "lambda *_: stop.set()" in text and not re.search(r"\bstop = threading\.Event\(\)", text)
