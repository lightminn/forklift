"""The frame ring (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.2, tests in 3; 5b-1)."""

from __future__ import annotations

import threading

import pytest

from forklift_core.sensors.frame_ring import FrameRing

MS = 1_000_000
HW = "hardware_clock"
PROFILE = "p" * 64
MOUNT = "0123456789ab"


def ring(**kw):
    args = dict(depth_bound_ns=40 * MS, color_bound_ns=None, receive_gap_ns=300 * MS, capacity=8, queue_max=8,
                color_pair_max_ns=67 * MS, camera_generation=3, profile_sha256=PROFILE, mount_record=MOUNT)
    args.update(kw)
    return FrameRing(**args)


def depth_payload(i):
    return {"z16": f"z{i}", "depth_scale": 0.001, "intrinsics": {"fx": 388.8, "coeffs": [0.0] * 5},
            "meta": {"frame_emitter_mode": 1}}


def color_payload(i):
    return {"pixels": f"c{i}", "intrinsics": {"fx": 600.0}, "extrinsics": {"rotation": [1.0] * 9,
                                                                             "translation": [0.015, 0.0, 0.0]}}


def feed(r, start, count, *, period_ms=67, fn0=100, dev0_ms=1000.0, stream="depth", t0_ms=1000):
    """``count`` frames at a steady period: host t1 = t0 + i x period, device time likewise (no drift)."""
    for i in range(count):
        t1 = (t0_ms + (start + i) * period_ms) * MS
        payload = depth_payload(start + i) if stream == "depth" else color_payload(start + i)
        r.push(stream, t1, fn0 + start + i, dev0_ms + (start + i) * period_ms, HW, payload)


def test_the_most_recent_unbroken_n_inside_the_interval_in_time_order():
    r = ring()
    feed(r, 0, 6)
    now = (1000 + 5 * 67 + 10) * MS
    w = r.window(0, now, 3, now)
    assert [f["frame_number"] for f in w.frames] == [103, 104, 105]
    assert w.token == (3, w.frame_gen) and w.camera_generation == 3
    assert w.profile_sha256 == PROFILE and w.mount_record == MOUNT


def test_a_frame_number_hole_breaks_the_run():
    r = ring()
    for fn, k in ((100, 0), (101, 1), (103, 2), (104, 3)):
        r.push("depth", (1000 + k * 67) * MS, fn, 1000.0 + k * 67, HW, depth_payload(k))
    now = (1000 + 3 * 67) * MS
    assert [f["frame_number"] for f in r.window(0, now, 2, now).frames] == [103, 104]
    assert r.window(0, now, 3, now) is None


def test_only_frames_whose_whole_interval_is_inside_count():
    r = ring()
    feed(r, 0, 4)
    t1_of_2 = (1000 + 2 * 67) * MS
    now = (1000 + 3 * 67) * MS
    # frame 2's interval is [t1 - 40 ms, t1]: a window starting 1 ns after its t0 leaves it out
    w = r.window(t1_of_2 - 40 * MS + 1, now, 2, now)
    assert w is None
    w = r.window(t1_of_2 - 40 * MS, now, 2, now)
    assert [f["frame_number"] for f in w.frames] == [102, 103]
    assert w.frames[0]["t0_ns"] == t1_of_2 - 40 * MS and w.frames[0]["t1_ns"] == t1_of_2


def test_argument_bounds():
    r = ring()
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    assert r.window(0, now, 0, now) is None
    assert r.window(now, 0, 1, now) is None
    with pytest.raises(ValueError):
        r.window(0, now, 9, now)


def test_a_receive_gap_opens_a_new_generation_and_the_stream_goes_on():
    r = ring()
    feed(r, 0, 3)
    g = r.window(0, 10**13, 1, (1000 + 2 * 67) * MS).frame_gen
    last = (1000 + 2 * 67) * MS
    r.push("depth", last + 400 * MS, 103, 1000.0 + 2 * 67 + 400, HW, depth_payload(3))
    r.push("depth", last + 467 * MS, 104, 1000.0 + 2 * 67 + 467, HW, depth_payload(4))
    w = r.window(0, 10**13, 2, last + 467 * MS)
    assert w.frame_gen == g + 1 and r.final is None
    assert [f["frame_number"] for f in w.frames] == [103, 104]
    assert r.window(0, 10**13, 3, last + 467 * MS) is None  # the older generation's frames never join


@pytest.mark.parametrize("why, push", [
    ("restart", lambda r, t: r.push("depth", t, 200, 10.0, HW, depth_payload(9))),
    ("domain_changed", lambda r, t: r.push("depth", t, 103, 1000.0 + 3 * 67, "system_time", depth_payload(9))),
    ("no_device_time", lambda r, t: r.push("depth", t, 103, None, HW, depth_payload(9))),
    ("clock_mismatch", lambda r, t: r.push("depth", t + 200 * MS, 103, 1000.0 + 3 * 67, HW, depth_payload(9))),
    ("lost:usb", lambda r, t: r.lost("usb", t)),
])
def test_clock_anomalies_delay_violation_and_loss_are_final(why, push):
    r = ring()
    feed(r, 0, 3)
    t = (1000 + 3 * 67) * MS
    push(r, t)
    assert r.window(0, 10**13, 1, t + 200 * MS) is None
    assert r.final == why
    feed(r, 10, 3, fn0=300, dev0_ms=90000.0, t0_ms=5000)
    assert r.window(0, 10**13, 1, (5000 + 12 * 67) * MS) is None


def test_a_queue_overflow_is_final_and_counted_apart_from_a_normal_expiry():
    r = ring(queue_max=4, capacity=4)
    feed(r, 0, 4)
    r.window(0, 10**13, 1, (1000 + 3 * 67) * MS)
    feed(r, 4, 2)  # the ring is full: the two oldest expire normally
    assert r.window(0, 10**13, 4, (1000 + 5 * 67) * MS) is not None
    assert r.counts["expired"] == 2 and r.counts["lost"] == 0 and r.final is None
    # while a commit holds the ring the callbacks only queue: five waiting in a queue of four, one dropped unjudged
    w = r.window(0, 10**13, 1, (1000 + 5 * 67) * MS)
    assert r.commit_if_valid(w.token, (1000 + 5 * 67) * MS, lambda: feed(r, 6, 5)) is True
    assert r.window(0, 10**13, 1, (1000 + 10 * 67) * MS) is None
    assert r.final == "overflow" and r.counts["lost"] == 1


def test_a_quiet_callback_is_seen_by_the_query_and_the_boundary_does_not_depend_on_when():
    def run(query_at_ms):
        r = ring()
        feed(r, 0, 3)
        last = (1000 + 2 * 67) * MS
        assert r.window(0, 10**13, 1, last + query_at_ms * MS) is None  # the gap found at the query
        # a frame received just after the boundary (last t1 + gap) whose interval starts before it
        r.push("depth", last + 320 * MS, 103, 1000.0 + 2 * 67 + 320, HW, depth_payload(3))
        r.push("depth", last + 380 * MS, 104, 1000.0 + 2 * 67 + 380, HW, depth_payload(4))
        w = r.window(0, 10**13, 1, last + 380 * MS)
        return r.counts["before_boundary"], [f["frame_number"] for f in w.frames], w.frame_gen

    assert run(301) == run(310) == run(379) == (1, [104], 2)


def test_still_valid_and_commit_if_valid_follow_the_token():
    r = ring()
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 2, now)
    assert r.still_valid(w.token, now)
    done = []
    assert r.commit_if_valid(w.token, now + 50 * MS, lambda: done.append(1)) is True and done == [1]
    # the camera queued for a while: the token's generation ended with the gap
    assert r.commit_if_valid(w.token, now + 301 * MS, lambda: done.append(2)) is False and done == [1]
    assert not r.still_valid(w.token, now + 301 * MS)


def test_the_bounded_read_judges_at_the_write_horizon_and_never_waits_on_a_held_lock():
    """10b-2 (Codex impl round 1 P1-3): the transmit gate's token read -- valid up to the receive gap after the last
    frame, not past it; either lock held past the budget answers not valid."""
    r = ring()
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 2, now)
    assert r.still_valid_bounded(w.token, now, now + 299 * MS)
    assert not r.still_valid_bounded(w.token, now, now + 301 * MS)  # the gap would have run out by the write
    assert r.still_valid(w.token, now)  # a horizon judged nothing into the ring
    for lock in (r._lock, r._queue_lock):  # noqa: SLF001
        lock.acquire()
        try:
            assert not r.still_valid_bounded(w.token, now, timeout_s=0.001)
        finally:
            lock.release()
    assert r.still_valid_bounded(w.token, now)


def test_the_bounded_read_has_one_deadline_for_both_queue_acquisitions():
    """Codex 10b-2 impl round 2 P2-2: the queue lock taken by someone else between the drain and the settle's own
    pruning never stretches the read past its bound; the read answers not valid."""
    import threading
    import time as time_

    r = ring()
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 2, now)
    drain_ = r._drain  # noqa: SLF001
    held, release = threading.Event(), threading.Event()

    def holder():
        with r._queue_lock:  # noqa: SLF001
            held.set()
            release.wait(1.0)

    def draining(**kw):
        out = drain_(**kw)
        threading.Thread(target=holder, daemon=True).start()
        held.wait(1.0)
        return out

    r._drain = draining  # noqa: SLF001
    began = time_.monotonic()
    try:
        ok = r.still_valid_bounded(w.token, now, timeout_s=0.002)
    finally:
        release.set()
    assert not ok and time_.monotonic() - began < 0.03


def test_a_loss_after_the_request_was_queued_refuses_the_commit():
    r = ring()
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 2, now)
    r.lost("usb", now + 10 * MS)
    done = []
    assert r.commit_if_valid(w.token, now + 20 * MS, lambda: done.append(1)) is False and done == []


def test_commit_if_valid_holds_the_ring_so_a_loss_cannot_land_between_check_and_commit():
    r = ring()
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 2, now)
    entered, release, order = threading.Event(), threading.Event(), []

    def commit():
        entered.set()
        release.wait(2)
        order.append("commit")

    def lose():
        entered.wait(2)
        r.lost("usb", now + 10 * MS)
        r.still_valid(w.token, now + 11 * MS)  # judges the loss: must wait for the commit to finish
        order.append("loss judged")

    t = threading.Thread(target=lose)
    t.start()
    th = threading.Thread(target=lambda: r.commit_if_valid(w.token, now + 5 * MS, commit))
    th.start()
    entered.wait(2)
    release.set()
    th.join(2)
    t.join(2)
    assert order == ["commit", "loss judged"]
    assert not r.still_valid(w.token, now + 12 * MS)


def test_a_stream_without_a_bound_or_on_an_unsupported_domain_is_diagnostic_only():
    r = ring(depth_bound_ns=None)
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    assert r.window(0, now, 1, now) is None and r.counts["diagnostic"] == 3
    r2 = ring()
    for k in range(3):
        r2.push("depth", (1000 + k * 67) * MS, 100 + k, 1000.0 + k * 67, "global_time", depth_payload(k))
    assert r2.window(0, now, 1, now) is None and r2.counts["diagnostic"] == 3 and r2.final is None


def test_frame_fields_are_given_whole():
    r = ring()
    feed(r, 0, 2)
    now = (1000 + 67) * MS
    f = r.window(0, now, 1, now).frames[0]
    assert f["z16"] == "z1" and f["depth_scale"] == 0.001 and f["intrinsics"]["fx"] == 388.8
    assert f["device_time_ms"] == 1067.0 and f["domain"] == HW and f["emitter"] == 1
    assert f["color"] is None


def color_ring(**kw):
    return ring(**{"color_bound_ns": 30 * MS, **kw})


def test_a_colour_frame_pairs_with_the_closest_depth_inside_the_largest_skew():
    r = color_ring()
    feed(r, 0, 4)
    # colour 10 ms after each depth frame
    for k in range(4):
        r.push("color", (1000 + k * 67 + 10) * MS, 500 + k, 2000.0 + k * 67, HW, color_payload(k))
    now = (1000 + 3 * 67 + 10) * MS
    w = r.window(0, now, 3, now)
    got = [(f["frame_number"], f["color"] and f["color"]["frame_number"]) for f in w.frames]
    assert got == [(101, 501), (102, 502), (103, 503)]
    c = w.frames[0]["color"]
    assert c["pixels"] == "c1" and c["intrinsics"]["fx"] == 600.0 and c["extrinsics"]["translation"][0] == 0.015
    assert c["t1_ns"] - c["t0_ns"] == 30 * MS


def test_equal_receipts_do_not_pair_when_the_colour_bound_makes_the_skew_too_large():
    r = color_ring(color_pair_max_ns=60 * MS, color_bound_ns=70 * MS)
    feed(r, 0, 2)
    for k in range(2):
        r.push("color", (1000 + k * 67) * MS, 500 + k, 2000.0 + k * 67, HW, color_payload(k))
    now = (1000 + 67) * MS
    w = r.window(0, now, 1, now)
    # depth.t1 - color.t0 = 70 ms > 60 ms
    assert w.frames[0]["color"] is None


def test_one_colour_frame_pairs_with_one_depth_frame_only():
    r = color_ring(color_pair_max_ns=100 * MS)
    feed(r, 0, 3)
    r.push("color", (1000 + 67 + 30) * MS, 500, 2000.0, HW, color_payload(0))
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 3, now)
    paired = [f["frame_number"] for f in w.frames if f["color"] is not None]
    assert paired == [101]  # t1 1097 ms: depth 101 (1067) is closer than 102 (1134)


def test_a_colour_frame_outside_the_window_does_not_pair():
    r = color_ring()
    feed(r, 0, 2)
    r.push("color", (1000 + 67 + 10) * MS, 500, 2000.0, HW, color_payload(0))
    now = (1000 + 67) * MS
    w = r.window(0, now, 1, now)  # colour t1 is after tb
    assert w.frames[0]["color"] is None


def test_capacity_and_queue_are_positive():
    with pytest.raises(ValueError):
        ring(capacity=0)
    with pytest.raises(ValueError):
        ring(queue_max=0)


# --- Codex 5b-1 round 1 -------------------------------------------------------------------------------------------


def test_a_colour_frame_taken_after_a_late_found_gap_is_kept():
    """P2-1: the gap is found by the next depth frame; a colour frame taken after the boundary stays."""
    r = color_ring(color_pair_max_ns=100 * MS)
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    r.push("color", 1350 * MS, 500, 2350.0, HW, color_payload(0))  # [1320, 1350]: after the boundary 1300
    r.push("depth", 1400 * MS, 101, 1400.0, HW, depth_payload(1))  # finds the gap: boundary 1300
    w = r.window(0, 10**13, 1, 1400 * MS)
    assert w.frame_gen == 2 and w.frames[0]["frame_number"] == 101
    assert w.frames[0]["color"] is not None and w.frames[0]["color"]["frame_number"] == 500
    q = color_ring(color_pair_max_ns=100 * MS)  # the same frames with a query in between: the same answer
    q.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    q.push("color", 1350 * MS, 500, 2350.0, HW, color_payload(0))
    q.window(0, 10**13, 1, 1340 * MS)
    q.push("depth", 1400 * MS, 101, 1400.0, HW, depth_payload(1))
    w2 = q.window(0, 10**13, 1, 1400 * MS)
    assert (w2.frame_gen, w2.frames[0]["color"]["frame_number"]) == (2, 500)


def test_a_depth_callback_in_flight_holds_off_the_querys_gap():
    """P2-1: a depth callback entered at 1280 ms is still copying at a 1310 ms query: no gap, its frame stays."""
    r = ring()
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    r.begin("depth", 1280 * MS)
    assert r.window(0, 10**13, 1, 1310 * MS) is not None  # still generation 1
    r.push("depth", 1280 * MS, 101, 1280.0, HW, depth_payload(1))
    w = r.window(0, 10**13, 2, 1320 * MS)
    assert w.frame_gen == 1 and [f["frame_number"] for f in w.frames] == [100, 101]
    assert r.counts["before_boundary"] == 0


def test_a_loss_notice_never_returns_between_a_commits_drain_and_its_decision():
    """P2-2: a loss notified after the commit's drain waits for the commit; it returns only once judged, and a
    commit asked after it returned is refused."""
    r = ring()
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 2, now)
    real_drain, order, threads = r._drain, [], []

    def drain_then_lose(**kw):
        drained = real_drain(**kw)
        r._drain = real_drain
        t = threading.Thread(target=lambda: (r.lost("usb", now + 1 * MS), order.append("lost returned")))
        threads.append(t)
        t.start()
        t.join(0.2)  # it waits for the ring the commit holds
        return drained

    r._drain = drain_then_lose
    assert r.commit_if_valid(w.token, now + 2 * MS, lambda: order.append("commit")) is True
    threads[0].join(2)
    assert order == ["commit", "lost returned"] and r.final == "lost:usb"
    assert r.commit_if_valid(w.token, now + 3 * MS, lambda: order.append("late")) is False and "late" not in order


def test_a_non_finite_device_time_is_final_and_does_not_hide_a_later_loss():
    """P2-3: both queued in one batch (as the callbacks leave them while a query holds the ring)."""
    r = ring()
    feed(r, 0, 2)
    t = (1000 + 2 * 67) * MS
    with r._queue_lock:
        r._queue.append(("f", "depth", t, 102, float("nan"), HW, depth_payload(2)))
        r._queue.append(("l", "usb", t + 1))
        r._nq += 1
    assert r.window(0, 10**13, 1, t + 2) is None
    assert r.final == "bad_device_time"


def test_a_window_pairs_each_colour_frame_once_within_that_window_only():
    """P3: the one-pair rule holds per window; another window may pair the same colour frame again."""
    r = color_ring(color_pair_max_ns=100 * MS)
    feed(r, 0, 3)
    r.push("color", (1000 + 67 + 30) * MS, 500, 2000.0, HW, color_payload(0))
    now = (1000 + 2 * 67) * MS
    a = r.window(0, now, 1, now)  # only depth 102: the colour frame pairs with it
    b = r.window(0, now, 3, now)  # depth 101 is nearer: it takes the colour frame here
    assert a.frames[0]["color"]["frame_number"] == 500
    assert [f["frame_number"] for f in b.frames if f["color"]] == [101]


# --- Codex 5b-1 round 2 -------------------------------------------------------------------------------------------


def _gen_and_kept(r, now):
    r.window(0, 10**13, 1, now)
    return r.frame_gen, [f["frame_number"] for f in r._streams["depth"].kept]


def test_a_failed_depth_copy_does_not_hide_the_gap_and_a_query_does_not_move_it():
    """P2-1: a callback that entered and failed is no reception. 1000 received, 1150 failed, 1470 received: the
    boundary is 1300 whether or not anyone asked at 1350 or 1460."""
    answers = []
    for q in (None, 1350, 1460):
        r = ring()
        r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
        r.begin("depth", 1150 * MS)
        r.abort("depth", 1150 * MS)
        if q is not None:
            r.window(0, 10**13, 1, q * MS)
        r.push("depth", 1470 * MS, 101, 1470.0, HW, depth_payload(1))
        answers.append((_gen_and_kept(r, 1470 * MS), r._boundary_ns))
    assert answers == [((2, [101]), 1300 * MS)] * 3


def test_failed_copies_without_a_notice_cannot_keep_an_old_token():
    """P2-1: entries that never finish stop holding the gap off one receive gap after they entered."""
    r = ring()
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    token = r.window(0, 10**13, 1, 1000 * MS).token
    for k in range(1, 7):
        r.begin("depth", (1000 + 200 * k) * MS)
    assert r.commit_if_valid(token, 2200 * MS, lambda: None) is False


def test_a_callback_entering_after_the_gap_does_not_hold_the_old_token():
    """P2-1: entered at 1400, the gap from 1000 already passed at 1300: the old token is refused at once."""
    r = ring()
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    token = r.window(0, 10**13, 1, 1000 * MS).token
    r.begin("depth", 1400 * MS)
    assert r.commit_if_valid(token, 1400 * MS, lambda: None) is False


def test_a_copy_longer_than_the_receive_gap_is_a_failed_reception():
    """P2-1: entered at 1100, copied until 1450 (more than the 300 ms gap): not kept, and the same answer with or
    without a query once its entry had expired."""
    answers = []
    for q in (None, 1420):
        r = ring()
        r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
        r.begin("depth", 1100 * MS)
        if q is not None:
            r.window(0, 10**13, 1, q * MS)
        r.push("depth", 1100 * MS, 101, 1100.0, HW, depth_payload(1), done_ns=1450 * MS)
        answers.append((_gen_and_kept(r, 1450 * MS), r.counts["late_copy"]))
    assert answers == [((2, []), 1)] * 2


def test_a_copy_inside_the_gap_is_kept_with_or_without_a_query():
    answers = []
    for q in (None, 1350):
        r = ring()
        r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
        r.begin("depth", 1250 * MS)
        if q is not None:
            r.window(0, 10**13, 1, q * MS)
        r.push("depth", 1250 * MS, 101, 1250.0, HW, depth_payload(1), done_ns=1360 * MS)
        answers.append(_gen_and_kept(r, 1360 * MS))
    assert answers == [(1, [100, 101])] * 2


# --- Codex 5b-1 round 3 -------------------------------------------------------------------------------------------


def test_a_push_landing_while_a_query_judges_makes_no_false_gap():
    """P2-1: the query reads the queue and the entries in flight in one step; a push between the two is in
    neither half alone."""
    r = ring()
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    r.begin("depth", 1280 * MS)
    real = r._frame

    def frame_then_push(*a):
        r._frame = real
        real(*a)
        r.push("depth", 1280 * MS, 101, 1280.0, HW, depth_payload(1), done_ns=1310 * MS)

    with r._queue_lock:
        r._queue.append(("f", "color", 1290 * MS, 500, 2290.0, HW, color_payload(0)))
        r._nq += 1
    r._frame = frame_then_push
    r.window(0, 10**13, 1, 1310 * MS)
    w = r.window(0, 10**13, 2, 1320 * MS)
    assert w.frame_gen == 1 and [f["frame_number"] for f in w.frames] == [100, 101]


def test_the_copy_end_is_read_on_the_rings_clock_when_the_frame_is_queued():
    """P2-1: with a clock the ring stamps the copy's end itself, inside the same step that queues it."""
    t = {"now": 1000 * MS}
    r = ring(clock=lambda: t["now"])
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    r.begin("depth", 1250 * MS)
    t["now"] = 1560 * MS
    r.push("depth", 1250 * MS, 101, 1250.0, HW, depth_payload(1))
    assert r.counts["late_copy"] == 1


def test_while_a_copy_past_the_gap_is_pending_an_old_token_is_refused_but_the_generation_stays():
    """P2-2: the cut waits for the copy, the commit does not: the old token is refused until the copy proves the
    stream unbroken."""
    r = ring()
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    token = r.window(0, 10**13, 1, 1000 * MS).token
    r.begin("depth", 1250 * MS)
    assert r.commit_if_valid(token, 1350 * MS, lambda: None) is False
    assert r.still_valid(token, 1350 * MS) is False and r.frame_gen == 1
    r.push("depth", 1250 * MS, 101, 1250.0, HW, depth_payload(1), done_ns=1360 * MS)
    assert r.commit_if_valid(token, 1360 * MS, lambda: None) is True


def test_an_entry_read_on_the_rings_clock_is_in_flight_as_it_is_read():
    """Round 4 P2-1: enter() reads the entry time and registers it in one step, so no query falls between."""
    t = {"now": 1000 * MS}
    r = ring(clock=lambda: t["now"])
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    t["now"] = 1280 * MS
    t1 = r.enter("depth")
    assert t1 == 1280 * MS and r._entering == [t1]
    t["now"] = 1310 * MS
    assert r.window(0, 10**13, 1, 1310 * MS) is not None and r.frame_gen == 1
    r.push("depth", t1, 101, 1280.0, HW, depth_payload(1))
    assert _gen_and_kept(r, 1320 * MS) == (1, [100, 101])


def test_a_query_judges_the_gap_on_the_rings_clock_when_it_holds_the_ring():
    """Round 4 P2-2: a commit asked at 1299 that gets the ring at 1310 is judged at 1310 (gap boundary 1300)."""
    t = {"now": 1000 * MS}
    r = ring(clock=lambda: t["now"])
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    token = r.window(0, 10**13, 1, 1000 * MS).token
    t["now"] = 1310 * MS
    assert r.commit_if_valid(token, 1299 * MS, lambda: None) is False


def test_with_a_clock_a_query_judges_on_the_rings_time_not_the_callers():
    """Round 5 P3: a caller's future now does not expire a copy in flight or cut the generation."""
    t = {"now": 1000 * MS}
    r = ring(clock=lambda: t["now"])
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    t["now"] = 1280 * MS
    t1 = r.enter("depth")
    t["now"] = 1290 * MS
    r.window(0, 10**13, 1, 1590 * MS)
    t["now"] = 1310 * MS
    r.push("depth", t1, 101, 1280.0, HW, depth_payload(1))
    assert _gen_and_kept(r, 0) == (1, [100, 101])


def test_only_a_query_reads_the_clock_a_push_and_a_loss_do_not_read_it_again():
    """Round 5 P2/P3: the push reads its copy end and nothing more; a loss is final without reading the clock."""
    calls = []
    r = ring(clock=lambda: calls.append(1) or 1000 * MS)
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    assert len(calls) == 1

    def boom():
        raise RuntimeError("clock")

    r._clock = boom
    r.lost("owner_closed", 1100 * MS)
    assert r.final == "lost:owner_closed"


def test_a_loss_without_a_time_is_final_and_a_final_ring_never_reads_the_clock():
    """Round 6: a loss whose time could not be read still ends the ring; queries of an ended ring answer without
    the clock."""
    calls = []
    r = ring(clock=lambda: calls.append(1) or 1000 * MS)
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    token = r.window(0, 10**13, 1, 0).token
    r.lost("device_removed", None)
    assert r.final == "lost:device_removed"

    def boom():
        raise RuntimeError("clock")

    r._clock = boom
    assert r.window(0, 10**13, 1, 0) is None
    assert r.still_valid(token, 0) is False
    assert r.commit_if_valid(token, 0, lambda: None) is False


def test_a_loss_kills_the_token_even_if_its_judgement_is_interrupted():
    """Round 7 P2: the token dies on the notice itself, apart from the time and from judging what was queued."""
    r = ring()
    feed(r, 0, 2)
    now = (1000 + 67) * MS
    token = r.window(0, now, 1, now).token
    with r._lock:  # a frame waits in the queue
        r.push("depth", now + 67 * MS, 102, 1000.0 + 2 * 67, HW, depth_payload(2))
    real = r._frame

    def interrupted(*a):
        r._frame = real
        raise KeyboardInterrupt

    r._frame = interrupted
    with pytest.raises(KeyboardInterrupt):
        r.lost("owner_closed")
    assert r.commit_if_valid(token, now + 70 * MS, lambda: None) is False
    assert r.final == "lost:owner_closed"


def test_kill_alone_ends_the_ring():
    r = ring()
    feed(r, 0, 2)
    now = (1000 + 67) * MS
    token = r.window(0, now, 1, now).token
    r.kill("owner_closed")
    assert r.still_valid(token, now) is False and r.final == "lost:owner_closed"


def test_an_ended_ring_still_counts_what_was_queued_after_it_ended():
    """Round 7 P3: frames queued while a query held the ended ring are judged (after_final) by the next query."""
    r = ring()
    feed(r, 0, 1)
    r.lost("usb")
    with r._lock:
        r.push("depth", 1100 * MS, 101, 1100.0, HW, depth_payload(1))
    assert r.window(0, 10**13, 1, 1200 * MS) is None
    assert r.counts["after_final"] == 1 and not r._queue


def test_a_copy_completed_after_a_kill_never_revives_the_token():
    """Round 8 P2/P3: the kill is a mark in the queue; whatever is queued after it is after the end."""
    r = ring()
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    token = r.window(0, 10**13, 1, 1000 * MS).token
    r.begin("depth", 1250 * MS)
    r.kill("device_removed")
    r.push("depth", 1250 * MS, 101, 1250.0, HW, depth_payload(1), done_ns=1360 * MS)
    assert r.counts["after_final"] == 1 and r.counts["kept"] == 1
    assert r.commit_if_valid(token, 1360 * MS, lambda: None) is False


def test_a_timed_loss_ends_at_the_same_boundary_whether_or_not_a_query_comes_first():
    """Round 8 P3: the mark and the loss time are posted together."""
    answers = []
    for query in (False, True):
        r = ring()
        r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
        if query:
            with r._lock:  # the loss is posted while a query holds the ring, then judged by the query
                r.kill("usb", 1400 * MS)
            r.window(0, 10**13, 1, 1400 * MS)
        else:
            r.lost("usb", 1400 * MS)
        answers.append((r.final, r._boundary_ns, r.frame_gen))
    assert answers[0] == answers[1] == ("lost:usb", 1400 * MS, 3)


def test_frames_after_a_kill_take_no_queue_place_and_are_counted_after_the_end():
    """Round 9 P3: counted at the push, before they could overflow the queue (queue_max 1)."""
    r = ring(queue_max=1)
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    with r._lock:
        r.kill("usb")
        r.push("depth", 1067 * MS, 101, 1067.0, HW, depth_payload(1))
        r.push("depth", 1134 * MS, 102, 1134.0, HW, depth_payload(2))
    r.window(0, 10**13, 1, 1200 * MS)
    assert r.final == "lost:usb" and r.counts["after_final"] == 2 and r.counts["lost"] == 0


def test_a_late_copy_takes_no_queue_place():
    """P3: decided at the push, before it could push a waiting frame out (queue_max 1)."""
    r = ring(queue_max=1)
    r.push("depth", 1000 * MS, 100, 1000.0, HW, depth_payload(0))
    with r._lock:  # a query holds the ring: the colour frame waits in the queue
        r.push("color", 1050 * MS, 500, 2050.0, HW, color_payload(0))
        r.push("depth", 1100 * MS, 101, 1100.0, HW, depth_payload(1), done_ns=1450 * MS)
    r.window(0, 10**13, 1, 1450 * MS)
    assert r.final is None and r.counts["late_copy"] == 1 and r.counts["lost"] == 0


# --- 5b-2a: the owner's lock-free loss probe (Codex 5b-2a review round 1 P1) ----------------------------------------


class Probe:
    """The owner's probe: unset until it is read the ``arm(k)``-th time after arming, set from that read on -- the
    loss arriving between one read and the next."""

    def __init__(self):
        self.reason, self.reads, self.set_at = None, 0, None
        self.first_read = None

    def arm(self, k):
        import threading

        self.reads, self.set_at, self.first_read = 0, k, threading.Event()

    def __call__(self):
        self.reads += 1
        if self.set_at is not None and self.reads >= self.set_at:
            self.reason = "device_removed"
        why = self.reason  # read before the event: a waiter woken by it cannot change this read's answer
        if self.first_read is not None:
            self.first_read.set()
        return why


def _probed_ring():
    p = Probe()
    r = ring(loss_probe=p)
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 2, now)
    assert w is not None
    return p, r, now, w


JUDGEMENTS = {
    "window": lambda r, now, w, done: r.window(0, now, 2, now) is not None,
    "still_valid": lambda r, now, w, done: r.still_valid(w.token, now),
    "commit_if_valid": lambda r, now, w, done: r.commit_if_valid(w.token, now, lambda: done.append(1)),
}


@pytest.mark.parametrize("name", sorted(JUDGEMENTS))
def test_a_probe_set_before_a_judgement_refuses_it_and_makes_the_ring_final(name):
    p, r, now, w = _probed_ring()
    p.arm(1)
    done = []
    assert JUDGEMENTS[name](r, now, w, done) is False and done == []
    assert r.final == "lost:device_removed"


@pytest.mark.parametrize("name", sorted(JUDGEMENTS))
def test_a_probe_set_during_the_settle_refuses_the_judgement(name):
    """Codex 5b-2a round 2 P3: each judgement reads the probe again after its settle (the second read)."""
    p, r, now, w = _probed_ring()
    p.arm(2)
    done = []
    assert JUDGEMENTS[name](r, now, w, done) is False and done == []
    assert r.final == "lost:device_removed"


def test_a_probe_set_during_the_settle_stops_the_window_before_it_pairs(monkeypatch):
    """Codex 5b-2a round 3 P3: the second read sits right after the settle -- nothing is paired once it is set."""
    p, r, now, w = _probed_ring()
    paired = []
    real = r._pair
    monkeypatch.setattr(r, "_pair", lambda run, colors: paired.append(1) or real(run, colors))
    p.arm(2)
    assert r.window(0, now, 2, now) is None and paired == []


def test_a_probe_set_while_the_window_pairs_colour_refuses_the_window():
    """Codex 5b-2a round 2 P3: read once more after the pairing and the frames' assembly (the third read)."""
    p, r, now, w = _probed_ring()
    p.arm(3)
    assert r.window(0, now, 2, now) is None and r.final == "lost:device_removed"


def test_a_loss_raised_while_a_commit_waits_for_the_queue_lock_refuses_it():
    import threading

    p, r, now, w = _probed_ring()
    p.arm(None)  # counted, never set by itself
    done, out = [], {}
    with r._queue_lock:  # noqa: SLF001 -- a push holding the queue lock while the commit waits for it
        t = threading.Thread(target=lambda: out.setdefault("ok", r.commit_if_valid(w.token, now,
                                                                                    lambda: done.append(1))))
        t.start()
        assert p.first_read.wait(5)  # the first read is past; the second waits behind the queue lock
        p.reason = "device_removed"
    t.join(5)
    assert out["ok"] is False and done == [] and r.final == "lost:device_removed"


def test_a_set_probe_refuses_without_waiting_for_the_queue_lock():
    import threading

    p = Probe()
    r = ring(loss_probe=p)
    feed(r, 0, 3)
    now = (1000 + 2 * 67) * MS
    w = r.window(0, now, 2, now)
    p.reason = "device_removed"
    out = {}
    with r._queue_lock:  # noqa: SLF001
        t = threading.Thread(target=lambda: out.setdefault("ok", r.commit_if_valid(w.token, now, lambda: None)))
        t.start()
        t.join(2)
        assert out == {"ok": False}  # answered while the queue lock is still held
