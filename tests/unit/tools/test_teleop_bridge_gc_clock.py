"""A garbage collection inside the link clock never freezes the bridge (2026-12-22, the truck: the console's main thread
waited for ever on ``PairClock``'s lock, which it held itself -- its gc callback read the same clock)."""

from __future__ import annotations

import gc
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import pytest  # noqa: E402
import teleop_bridge as tb  # noqa: E402

from forklift_core.hostclock import PairClock, mono_ns  # noqa: E402
from forklift_core.plant.record_sync import PauseProbe  # noqa: E402


def bridge():
    b = object.__new__(tb.Bridge)
    b.clock, b._gc_ms, b._gc_t0 = PairClock(raw=mono_ns), 0.0, None
    return b


def ends(work, wait_s=5.0) -> bool:
    """Whether ``work`` came to its end in time; what it raised is raised here (Codex r1 P2)."""
    raised = []

    def run():
        try:
            work()
        except BaseException as e:  # noqa: BLE001
            raised.append(e)

    t = threading.Thread(target=run, daemon=True)
    t.start()
    t.join(wait_s)
    if raised:
        raise raised[0]
    return not t.is_alive()


def test_the_callbacks_end_while_the_clocks_lock_is_held_and_still_time_the_collection():
    b, probe = bridge(), PauseProbe()

    def collection():
        for cb in (b._gc_cb, probe._on_gc):
            cb("start", {"generation": 2})
        time.sleep(0.01)
        for cb in (b._gc_cb, probe._on_gc):
            cb("stop", {"generation": 2, "collected": 0})

    with b.clock._lock:  # as at a collection that begins inside PairClock.__call__
        assert ends(collection), "a gc callback waits for the link clock's lock"
    assert 9.0 < b._gc_ms < 1000.0


@pytest.mark.parametrize("read", (False, True))
def test_a_loop_that_stamps_and_keeps_tuples_goes_on_through_its_collections(read):
    """The whole path: on Python 3.12 (the truck's) the old callback stopped both loops at once. ``read``: the RAW twin
    looked up, where the truck's main thread stood (its C stack: a gc callback, no slot call below the collection)."""
    b, n, seen = bridge(), 20000, [0]

    def count(phase, info):
        seen[0] += phase == "stop"

    def loop():
        kept, stamp = [], b.clock()
        for i in range(n):
            b.clock.raw_of(stamp) if read else b.clock()
            kept.append((i, None))

    gc.callbacks.extend((b._gc_cb, count))
    try:
        assert ends(loop, 20.0), "the loop stopped inside the link clock"
    finally:
        gc.callbacks.remove(b._gc_cb)
        gc.callbacks.remove(count)
    assert seen[0] > 0
