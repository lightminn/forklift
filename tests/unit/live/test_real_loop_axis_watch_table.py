"""The wait's axis watch with the measured play table (docs/plans/2026-12-22-operating-link-play.md 2a, Codex r1-r2 P2):
leaving a wait, straight may ask the motor over the play -- 2-3 deg for the same wheels, more than the watch's 0.02 rad on
the first DRIVE's STATE. What a DRIVE written since the hold asked of the motor is no move of its own; past it still is."""

from dataclasses import replace

import pytest
import real_loop_rig as rig
from test_real_loop_6a_gate import driving, holding, installing
from test_real_loop_cusp_presteer import moving
from test_real_loop_stop_replan import drives_since

from forklift_core.live import real_loop as rl
from forklift_core.plant import steer_link
from forklift_core.plant.link_play import LinkPlay


def table(monkeypatch):
    play = LinkPlay(steer_link.load(use="loose"), rig.KIN.cfg.steering)
    monkeypatch.setattr(rig.KIN, "play", play)


def watched(r, q0, sent=()):
    r.loop._axis = {"h0": float(r.mcu.lift), "q0": q0, "end_pending": False, "seq": 1}  # noqa: SLF001
    for q in sent:
        r.loop._axis_sent(q)  # noqa: SLF001
    return r


def judged(r, q):
    r.loop._axis_trip = None  # noqa: SLF001
    r.loop._axis_judge(replace(r.mcu.state(), steering_rad=q))  # noqa: SLF001
    return r.loop._axis_trip  # noqa: SLF001


def test_what_was_asked_since_the_hold_is_no_move_of_its_own_and_past_it_is(monkeypatch):
    table(monkeypatch)
    r = watched(driving(), 0.0, sent=(0.032, 0.052))
    assert judged(r, 0.021) is None and judged(r, 0.052 + 0.019) is None
    assert judged(r, 0.052 + 0.021) == "steer" and judged(r, -0.021) == "steer"


def test_before_any_drive_and_without_the_table_the_watch_is_as_it_was(monkeypatch):
    r = watched(driving(), 0.0, sent=(0.05,))
    assert judged(r, 0.021) == "steer"
    table(monkeypatch)
    assert judged(watched(r, 0.0), 0.021) == "steer"


@pytest.mark.parametrize("alternate", (False, True))
def test_a_wait_left_over_the_play_drives_on_and_is_not_stopped(monkeypatch, alternate):
    """The whole way: a real hold at 0, the motor drifted +0.012 in it, straight asked; and the same with a wait on every
    other tick (Codex r2 P2-1: a hand-over frame each time would never let it drive)."""
    table(monkeypatch)
    r = driving()
    r.mcu.q = 0.0
    holding(r)
    r.loop._axis["q0"] = 0.0  # noqa: SLF001
    r.mcu.q = 0.012
    k = len(r.transport.sent)
    r.loop.evidence = r._ev0  # noqa: SLF001 -- the snapshot installed: the wait ends
    for n in range(200):
        rec = r.tick()
        assert "wait_axis_moved" not in str(rec.reason), rec.reason
        if len(moving(drives_since(r, k))) >= 5:
            break
        if alternate:
            if n % 2 == 0:
                r._ev0 = installing(r)  # noqa: SLF001
            else:
                r.loop.evidence = r._ev0  # noqa: SLF001
    frames = moving(drives_since(r, k))
    assert len(frames) >= 5 and max(abs(m.steering_rad) for m in frames) > rl.WAIT_STEER_MOVE_RAD
