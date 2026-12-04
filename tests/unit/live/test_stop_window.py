"""Design docs/design/2026-12-04-real-recognition-bc.md 2: the stop window tracker (pure)."""
import pytest

from forklift_core.live.stop_window import StopWindowTracker

KEY = (1, 0)


def test_no_window_until_the_loop_reports_a_still_span():
    tr = StopWindowTracker("s1")
    assert tr.update(10, None, KEY) is None
    assert tr.current() is None


def test_a_still_span_opens_one_window_from_its_first_tick():
    tr = StopWindowTracker("s1")
    sid = tr.update(100, 7, KEY)
    assert sid is not None and tr.update(200, 7, KEY) == sid
    assert tr.t_start(sid) == 100
    assert tr.covers(sid, 100, 200)
    assert not tr.covers(sid, 99, 150)        # began before the window
    assert not tr.covers(sid, 150, 201)       # ends after the last tick seen
    assert not tr.covers(sid, 180, 150)       # t0 after t1


def test_the_window_closes_when_the_still_span_ends_and_never_reopens():
    tr = StopWindowTracker("s1")
    sid = tr.update(100, 7, KEY)
    assert tr.update(150, None, KEY) is None
    assert not tr.covers(sid, 100, 120)        # closed windows cover nothing (design 2)
    assert tr.update(160, 7, KEY) is None      # the same serial after a close is not the same stop again
    new = tr.update(170, 8, KEY)
    assert new is not None and new != sid and tr.t_start(new) == 170


def test_a_new_serial_replaces_the_window():
    tr = StopWindowTracker("s1")
    a = tr.update(100, 7, KEY)
    b = tr.update(120, 8, KEY)
    assert a != b and not tr.covers(a, 100, 110) and tr.covers(b, 120, 120)


def test_a_relocalization_closes_the_window_even_when_the_still_span_goes_on():
    tr = StopWindowTracker("s1")
    sid = tr.update(100, 7, KEY)
    assert tr.update(130, 7, (2, 0)) is None
    assert not tr.covers(sid, 100, 120)
    assert tr.update(140, 7, (2, 0)) is None   # that span stays spent
    assert tr.update(150, 9, (2, 0)) is not None


def test_stop_ids_are_unique_across_sessions_and_hashable():
    a = StopWindowTracker("s1").update(100, 7, KEY)
    b = StopWindowTracker("s2").update(100, 7, KEY)
    assert a != b and len({a, b}) == 2


def test_time_must_not_go_backwards():
    tr = StopWindowTracker("s1")
    tr.update(100, 7, KEY)
    with pytest.raises(ValueError):
        tr.update(90, 7, KEY)


def test_a_second_relocalization_does_not_reopen_the_same_still_span():
    tr = StopWindowTracker("s1")
    tr.update(100, 7, KEY)
    assert tr.update(110, 7, (2, 0)) is None
    assert tr.update(120, 7, (3, 0)) is None   # closed until a new still serial (Codex 10a round 1 P3)
    assert tr.update(130, 8, (3, 0)) is not None
