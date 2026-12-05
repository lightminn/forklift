"""Plan docs/plans/2026-12-05-recognition-attempt.md 1 (frames_short row): ``FrameRing.window(..., n, min_n=1)`` picks
the longest consecutive run up to ``n`` (the latest among equals) under one lock and one queue drain."""

from __future__ import annotations

from test_frame_ring import HW, MS, depth_payload, feed, ring


def _push(r, fns):
    for k, fn in enumerate(fns):
        r.push("depth", (1000 + k * 67) * MS, fn, 1000.0 + k * 67, HW, depth_payload(k))
    return (1000 + (len(fns) - 1) * 67) * MS


def test_a_full_run_is_taken_as_without_min_n():
    r = ring()
    feed(r, 0, 6)
    now = (1000 + 5 * 67 + 10) * MS
    w = r.window(0, now, 3, now, min_n=1)
    assert [f["frame_number"] for f in w.frames] == [103, 104, 105]


def test_the_longest_run_is_taken_when_none_is_full():
    r = ring()
    now = _push(r, [100, 101, 102, 104, 105])  # runs of three then two; n = 5
    w = r.window(0, now, 5, now, min_n=1)
    assert [f["frame_number"] for f in w.frames] == [100, 101, 102]
    assert r.window(0, now, 5, now) is None  # without min_n: nothing, as today


def test_the_latest_run_wins_among_equals():
    r = ring()
    now = _push(r, [100, 101, 103, 104])
    w = r.window(0, now, 4, now, min_n=1)
    assert [f["frame_number"] for f in w.frames] == [103, 104]


def test_min_n_is_a_floor():
    r = ring()
    now = _push(r, [100, 102, 104])
    assert r.window(0, now, 3, now, min_n=2) is None
    assert len(r.window(0, now, 3, now, min_n=1).frames) == 1


def test_no_frame_inside_is_none():
    r = ring()
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    assert r.window(now + 1, now + 2, 3, now + 2, min_n=1) is None


def test_a_short_run_waits_for_a_copy_received_by_the_span_end():
    """Codex bundle-3 impl round 1 P2: a frame received before the deadline and still copying is not cut away."""
    r = ring()
    _push(r, [100, 101])
    t2 = (1000 + 2 * 67) * MS
    r.begin("depth", t2)  # frame 102 received at t2, its copy in flight
    end = t2 + 5 * MS
    assert r.window(0, end, 3, end, min_n=1) is None  # wait: the copy decides
    r.push("depth", t2, 102, 1000.0 + 2 * 67, HW, depth_payload(2))
    w = r.window(0, end, 3, end, min_n=1)
    assert [f["frame_number"] for f in w.frames] == [100, 101, 102]


def test_a_copy_entered_after_the_span_end_does_not_hold_the_short_run():
    r = ring()
    _push(r, [100, 101])
    end = (1000 + 67) * MS + 5 * MS
    r.begin("depth", end + 10 * MS)
    assert len(r.window(0, end, 3, end, min_n=1).frames) == 2


def test_a_copy_pushed_right_after_the_queue_snapshot_still_holds_the_short_run():
    """Codex bundle-3 impl round 2 P2: the push landing between the queue snapshot and the run's choice is judged on
    the snapshot (in flight there), not on the later state (pushed, so no longer in flight)."""
    r = ring()
    _push(r, [100, 101])
    t2 = (1000 + 2 * 67) * MS
    r.begin("depth", t2)
    orig = r._drain

    def drain(**kw):
        out = orig(**kw)
        r.push("depth", t2, 102, 1000.0 + 2 * 67, HW, depth_payload(2))  # queued; the ring's lock is held
        r._drain = orig
        return out

    r._drain = drain
    end = t2 + 5 * MS
    assert r.window(0, end, 3, end, min_n=1) is None
    assert [f["frame_number"] for f in r.window(0, end, 3, end, min_n=1).frames] == [100, 101, 102]
