"""Transport plan PR-a 3: the real truck's cusp watch -- a stall at a gear cusp is held at zero and reported, never
an ownership or candidate check (the real layer has none), never ``end`` (an exception) or ``force_replan``."""

from types import SimpleNamespace

import numpy as np

from forklift_core.control.path_tracking import TrackingCommand
from forklift_core.live.real_cusp import RealCuspMonitor


class Trk:
    """A tracker stand-in: a 1 m path whose first leg ends at a cusp at 0.6 m."""

    def __init__(self, leg=0, remaining=0.02, cusp=True):
        self.leg_index, self._remaining = leg, remaining
        self.leg_end_index = 30 if cusp else 99
        self._poses = np.zeros((100, 3))

    def path_arrays(self):
        return self._poses, np.ones(100), np.zeros(100)

    def leg_remaining_m(self):
        return self._remaining


def cmd(status="tracking", progress=0.58, failure=None, speed=0.03):
    return TrackingCommand(speed, 0.0, status, progress, 0, 0.004, 0.081, failure=failure, at_cusp=True)


def tick(m, t, trk, raw, phase="transport"):
    return m.tick(t, phase, trk, raw, raw, rear=np.zeros(3), excluded=None, retry_stand=False,
                  standing=lambda: True, stopped=lambda: True, alive=lambda: True, ownership=None, judge_now=None,
                  scan_id=None, replan_pending=None, prefix_occupied=None, release_update=None, watch_since_s=None)


def test_the_contract_the_core_reads():
    m = RealCuspMonitor()
    assert m.latch is None and m.holds_observe() is False and m.handed("transport") is None
    m.shift_time(3.0)  # nothing held: no error


def test_a_failure_at_the_cusp_is_held_at_zero_and_reported_once_without_end():
    m, trk = RealCuspMonitor(), Trk()
    r = tick(m, 1.0, trk, cmd("failed", failure="endpoint_heading", speed=0.0))
    assert r.end is None and r.force_replan is False and r.hold is True
    assert r.tracking.speed_mps == 0.0 and r.tracking.status == "braking"
    assert m.stop["reason"] == "failed" and abs(m.stop["yaw_error_rad"] - 0.081) < 1e-12
    r = tick(m, 1.02, trk, cmd())  # held while the key stays
    assert r.hold and r.tracking.speed_mps == 0.0 and len(m.records) == 1


def test_no_progress_for_two_seconds_near_the_cusp_is_a_stall():
    m, trk = RealCuspMonitor(), Trk(remaining=0.04)  # 4 cm left: past the 8 mm brake window, inside 5 cm
    for k in range(100):  # 2 s at 50 Hz, 0.5 mm of progress
        r = tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.58 + 0.000005 * k))
        assert not r.hold
    r = tick(m, 3.02, trk, cmd(progress=0.5805))
    assert r.hold and m.stop["reason"] == "no_progress"


def test_a_stand_the_obstacle_layer_owns_is_not_a_stall_and_the_window_restarts_after_it():
    """Codex PR-a independent round 1 P2-2: the obstacle permission holding the truck at zero near a cusp owns that
    stop (as the Isaac monitor's ownership branch); the watch restarts its 2 s once the layer lets go."""
    m, trk = RealCuspMonitor(), Trk(remaining=0.04)
    m.note_obstacle(True)
    for k in range(200):  # 4 s held by the layer, no progress
        assert not tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.58)).hold
    m.note_obstacle(False)
    for k in range(100):  # the layer let go: a fresh 2 s window before any stall
        assert not tick(m, 5.0 + 0.02 * k, trk, cmd(progress=0.58)).hold
    assert tick(m, 7.02, trk, cmd(progress=0.58)).hold and m.stop["reason"] == "no_progress"


def test_a_tracker_failure_is_held_even_while_the_obstacle_layer_holds():
    m, trk = RealCuspMonitor(), Trk()
    m.note_obstacle(True)
    assert tick(m, 1.0, trk, cmd("failed", failure="endpoint_heading", speed=0.0)).hold


def test_progress_far_from_a_cusp_or_at_the_final_goal_is_not_watched():
    m = RealCuspMonitor()
    for k in range(200):
        assert not tick(m, 0.02 * k, Trk(remaining=0.2), cmd(progress=0.4)).hold  # 20 cm left
        assert not tick(m, 0.02 * k, Trk(cusp=False), cmd("failed", failure="endpoint_heading")).hold  # the goal
    assert m.stop is None


def test_a_new_leg_tracker_or_phase_resets_the_stop():
    m, trk = RealCuspMonitor(), Trk()
    tick(m, 1.0, trk, cmd("failed", failure="endpoint_heading"))
    assert m.stop is not None
    assert not tick(m, 1.02, Trk(leg=1, remaining=0.3), cmd()).hold and m.stop is None
    tick(m, 1.04, trk, cmd("failed", failure="endpoint_heading"))
    assert not tick(m, 1.06, trk, cmd(), phase="return_home").hold and m.stop is None
    m.reset()
    assert m.stop is None


def test_a_stall_on_ticks_that_never_land_on_the_two_second_boundary_is_still_caught():
    """Codex transport round 23 P1: the loop's ticks are wake-up times (20.1 ms apart here) -- the window keeps the
    newest sample at least 2 s old, so a held stall is caught within one tick of 2 s, whatever the spacing."""
    m, trk = RealCuspMonitor(), Trk(remaining=0.04)
    t, caught = 1.0, None
    for k in range(200):
        r = tick(m, t, trk, cmd(progress=0.58))
        if r.hold:
            caught = t
            break
        t += 0.0201
    assert caught is not None and 2.0 <= caught - 1.0 <= 2.0 + 0.0201 + 1e-9
    assert m.stop["reason"] == "no_progress"


def test_a_window_with_progress_older_than_two_seconds_is_not_a_stall():
    """The sample kept at the window's old end is the newest at least 2 s old: progress made before it does not count
    against a stall, progress inside it does."""
    m, trk = RealCuspMonitor(), Trk(remaining=0.04)
    t = 1.0
    for k in range(120):  # 2.4 s, the first 0.3 s moving 2 cm, then held
        tick(m, t, trk, cmd(progress=0.58 + min(k, 15) * 0.0013))
        t += 0.0201
    assert m.stop is not None and m.stop["reason"] == "no_progress"
    m2 = RealCuspMonitor()
    t, judged = 1.0, 0
    for k in range(250):  # 5 s moving 1.5 cm per 2 s: judged on every tick past 2 s, never a stall (Codex round 24)
        r = tick(m2, t, trk, cmd(progress=0.58 + k * 0.00015))
        assert not r.hold, t
        judged += t - 1.0 >= 2.0
        t += 0.0201
    assert judged > 100 and m2.stop is None


def pending(progress=0.598, yaw=0.06):
    return TrackingCommand(0.0, 0.0, "braking", progress, 0, 0.004, yaw, at_cusp=True, cusp_pending=True)


def test_a_cusp_held_for_judgement_is_a_stop_at_once_named_cusp_pending():
    """Real cusp continue (lead 2026-12-06): a cusp heading miss the tracker holds for judgement (``cusp_pending``,
    the real core's ``real_cusp_release_rad``) is published at once -- no 2 s window -- with its own reason, the one
    the loop may release; a plain stall keeps ``no_progress`` / ``failed``."""
    m, trk = RealCuspMonitor(), Trk(remaining=0.004)
    r = tick(m, 1.0, trk, pending())
    assert r.hold and r.tracking.speed_mps == 0.0
    assert m.stop["reason"] == "cusp_pending" and abs(m.stop["yaw_error_rad"] - 0.06) < 1e-12


def test_a_cusp_pending_is_published_even_while_the_obstacle_layer_holds():
    m, trk = RealCuspMonitor(), Trk(remaining=0.004)
    m.note_obstacle(True)
    assert tick(m, 1.0, trk, pending()).hold and m.stop["reason"] == "cusp_pending"
