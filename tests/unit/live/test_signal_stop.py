"""live/signal_stop.py: a signal in the middle of the wait ends it, whatever the main thread was doing."""

from __future__ import annotations

import re
import signal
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


def test_a_handler_never_waits_for_the_thread_it_interrupted():
    """2000 timer signals, each into a run of short waits (``threading.Event`` never came back within a few dozen)."""
    if threading.current_thread() is not threading.main_thread():
        pytest.skip("signals go to the main thread")
    now = [None]
    old = signal.signal(signal.SIGALRM, lambda *_: now[0].set())
    try:
        for k in range(2000):
            now[0] = s = SignalStop()
            signal.setitimer(signal.ITIMER_REAL, 1e-4 + k % 50 * 1e-6)
            end = time.monotonic() + 5
            while not s.is_set():
                assert time.monotonic() < end
                s.wait(1e-5)
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, old)


@pytest.mark.parametrize("tool", ["real_autonomy.py", "real_slam_bridge.py"])
def test_the_truck_s_tools_stop_by_it(tool):
    text = (TOOLS / tool).read_text()
    assert "lambda *_: stop.set()" in text and not re.search(r"\bstop = threading\.Event\(\)", text)
