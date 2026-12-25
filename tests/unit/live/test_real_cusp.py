"""Transport plan PR-a 3: the real truck's cusp watch -- a stall at a gear cusp is held at zero and reported, never
an ownership or candidate check (the real layer has none), never ``end`` (an exception) or ``force_replan``."""

from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.control.path_tracking import TrackerConfig, TrackingCommand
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


# --- transport plan PR-b 4+0: the branch order with stop replans on (``replan_phases``) ----------------------------
REPLAN = ("transport", "return_home")


def off(remaining=0.2, cusp=True, failure="cross_track", off_path=True, status="failed"):
    return TrackingCommand(0.0, 0.0, status, 0.3, 0, 0.36, 0.02, failure=failure, at_cusp=cusp, off_path=off_path)


def test_off_path_anywhere_on_the_leg_is_a_stop_at_once_with_replans_on():
    """PR-b 0(a): off the path (the tracker's cross-track failure, or off_path now) far from any cusp is held at zero
    at once under ``off_path`` -- before the cusp branches; the default monitor keeps today's behaviour."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    r = tick(m, 1.0, Trk(remaining=0.2), off())
    assert r.hold and r.tracking.speed_mps == 0.0 and m.stop["reason"] == "off_path"
    m2 = RealCuspMonitor(replan_phases=REPLAN)
    assert tick(m2, 1.0, Trk(remaining=0.2), off(status="tracking", failure=None)).hold  # off_path alone
    assert m2.stop["reason"] == "off_path"
    m3 = RealCuspMonitor(replan_phases=REPLAN)  # a cross-track failure at the cusp is off path, not "failed"
    assert tick(m3, 1.0, Trk(remaining=0.02), off(remaining=0.02)).hold and m3.stop["reason"] == "off_path"
    m4 = RealCuspMonitor()
    assert not tick(m4, 1.0, Trk(remaining=0.2), off()).hold and m4.stop is None
    m5 = RealCuspMonitor(replan_phases=REPLAN)  # another phase: as today
    assert not tick(m5, 1.0, Trk(remaining=0.2), off(), phase="approach").hold


def drive(m, t0, trk, progress, n=101, phase="transport", speed=0.03, obstacle=False, dt=0.02, odom=None):
    """Ticks with the loop's note before each monitor tick: the applied speed (``speed``) and the odometry travel
    (``odom(k)``, the progress itself unless given -- a SLAM-only change of the control pose moves progress, not it)."""
    odom = odom or progress
    held = None
    for k in range(n):
        m.note_request(speed, odom(k))
        m.note_obstacle(obstacle)
        if tick(m, t0 + dt * k, trk, cmd(progress=progress(k)), phase=phase).hold:
            held = t0 + dt * k
            break
    return held


def test_a_stall_with_written_drive_requests_is_a_stop_named_stalled():
    """PR-b 0(c): two seconds of written drive requests (6 cm commanded at 0.03 m/s) with under a quarter of it
    travelled, away from a cusp's reach -- on any leg, the final one outside its end window too."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    held = drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3 + 0.00004 * k)
    assert held is not None and 2.0 <= held - 1.0 <= 2.0 + 0.02 + 1e-9 and m.stop["reason"] == "stalled"
    m2 = RealCuspMonitor(replan_phases=REPLAN)
    assert drive(m2, 1.0, Trk(remaining=0.3, cusp=False), lambda k: 0.3) is not None
    assert m2.stop["reason"] == "stalled"


def test_a_slow_request_followed_or_too_little_commanded_travel_is_not_a_stall():
    """Codex PR-b round 15 P2: 0.002 m/s followed for 2 s (4 mm) is no stall -- the commanded travel is under 2 cm;
    a truck that keeps up with 0.03 m/s is no stall either."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3 + 0.00004 * k, n=300, speed=0.002) is None
    m = RealCuspMonitor(replan_phases=REPLAN)
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3 + 0.0006 * k, n=300) is None


def test_a_zero_frame_an_obstacle_stand_or_a_skipped_follow_restarts_the_window():
    for kw in ({"speed": 0.0}, {"obstacle": True}):
        m = RealCuspMonitor(replan_phases=REPLAN)
        assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3, n=300, **kw) is None and m.stop is None
    m = RealCuspMonitor(replan_phases=REPLAN)  # a zero frame inside the window restarts it
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3, n=90) is None
    m.note_request(0.0, 0.3)  # a zero applied speed, then follow skipped (a plan wait): no monitor tick
    held = drive(m, 2.82, Trk(remaining=0.3), lambda k: 0.3)
    assert held is not None and held - 2.82 >= 2.0 - 1e-9
    m = RealCuspMonitor(replan_phases=REPLAN)  # Codex round 15: follow skipped for 1 s, then resumed
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3, n=90) is None
    held = drive(m, 3.0, Trk(remaining=0.3), lambda k: 0.3)
    assert held is not None and held - 3.0 >= 2.0 - 1e-9
    m = RealCuspMonitor()  # replans off: never watched (today's monitor)
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3, n=300) is None
    m = RealCuspMonitor(replan_phases=REPLAN)  # another phase
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3, n=300, phase="approach") is None


def test_a_stall_inside_the_final_legs_end_window_is_an_end_stall():
    """Codex PR-b round 15 P2-3: within 5 cm of the final goal (3 cm left, 0.045 m/s asked, not followed) the stop is
    ``end_stall`` -- the core's endpoint branch takes it (warn and arrive), never a replan; off path there is still off
    path."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    assert drive(m, 1.0, Trk(remaining=0.03, cusp=False), lambda k: 0.97, speed=0.045) is not None
    assert m.stop["reason"] == "end_stall"
    m = RealCuspMonitor(replan_phases=REPLAN)
    assert tick(m, 1.0, Trk(remaining=0.03, cusp=False), off(remaining=0.03, cusp=False)).hold
    assert m.stop["reason"] == "off_path"


def test_a_slow_request_stalls_once_the_window_holds_two_centimetres_commanded():
    """Codex PR-b round 16 P2-4: 0.0075 m/s asked and not followed -- 15 mm in 2 s; the window keeps growing until
    it holds 2 cm commanded (about 2.67 s), then it is a stall."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    held = drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3, n=300, speed=0.0075)
    assert held is not None and 2.6 <= held - 1.0 <= 2.75 and m.stop["reason"] == "stalled"
    m = RealCuspMonitor(replan_phases=REPLAN)  # 5 mm from the final goal: the end window's own stall
    assert drive(m, 1.0, Trk(remaining=0.005, cusp=False), lambda k: 0.995, n=300, speed=0.0075) is not None
    assert m.stop["reason"] == "end_stall"


def test_progress_from_a_slam_correction_alone_is_no_motion():
    """Codex PR-b round 16 P2-4: the path progress moves with a correction of the control pose (16 mm/s here) while
    the odometry stands -- the stall is judged on the odometry."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3 + 0.00032 * k, odom=lambda k: 5.0) is not None
    assert m.stop["reason"] == "stalled"


def test_a_late_off_path_replaces_a_held_stop():
    """Codex PR-b round 16 P1-2: an end stall held, then 40 cm off the path -- the stop becomes off_path (a new record,
    a new time), never an end stall the endpoint branch could take as an arrival."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    trk = Trk(remaining=0.03, cusp=False)
    assert drive(m, 1.0, trk, lambda k: 0.97, speed=0.045) is not None and m.stop["reason"] == "end_stall"
    r = tick(m, 3.5, trk, off(remaining=0.03, cusp=False, status="tracking", off_path=False))  # cross_track kept
    assert r.hold and m.stop["reason"] == "off_path" and m.stop["t"] == 3.5 and len(m.records) == 2
    assert tick(m, 3.52, trk, off(remaining=0.03, cusp=False)).hold and len(m.records) == 2  # held, no new record
    m = RealCuspMonitor()  # replans off: the held stop stays as today
    tick(m, 1.0, Trk(), cmd("failed", failure="endpoint_heading", speed=0.0))
    assert tick(m, 1.02, Trk(), off(remaining=0.02)).hold and m.stop["reason"] == "failed"


def test_a_normal_arrival_passes_through_a_full_stall_window():
    """Codex PR-b round 17 P2-3: the tick the tracker arrives (inside 8 mm) is an arrival, even with a stall window
    that would latch on it -- never an end stall."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    trk = Trk(remaining=0.006, cusp=False)
    assert drive(m, 1.0, trk, lambda k: 0.994, n=99, speed=0.03) is None  # 1.96 s, not yet a stall
    m.note_request(0.03, 0.994)
    arrived = TrackingCommand(0.0, 0.0, "arrived", 0.995, 0, 0.004, 0.01)
    r = tick(m, 3.0, trk, arrived)
    assert not r.hold and r.tracking.status == "arrived" and m.stop is None


def test_a_held_end_stall_gives_way_to_a_normal_arrival_on_a_later_tick():
    """Codex PR-b round 18 P2-3: the end stall held, then the tracker arrives inside its tolerance -- the stop clears
    and the arrival passes (off path still first)."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    trk = Trk(remaining=0.03, cusp=False)
    assert drive(m, 1.0, trk, lambda k: 0.97, speed=0.045) is not None and m.stop["reason"] == "end_stall"
    arrived = TrackingCommand(0.0, 0.0, "arrived", 0.995, 0, 0.004, 0.01)
    r = tick(m, 3.5, trk, arrived)
    assert not r.hold and r.tracking.status == "arrived" and m.stop is None


def test_a_stall_found_on_a_tick_the_loop_turns_into_a_wait_is_withdrawn():
    """Codex PR-b round 18 P2-4: a wait first seen at the first-byte gate (after follow) -- a stall decided on that
    very tick is not confirmed (the wait's own zero is sent); an older stop stays."""
    m = RealCuspMonitor(replan_phases=REPLAN)
    held = drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3)
    assert held is not None and m.stop["reason"] == "stalled"
    m.withdraw_new_stall()
    assert m.stop is None and len(m.records) == 1 and m.records[0].get("withdrawn") is True
    assert drive(m, held + 0.02, Trk(remaining=0.3), lambda k: 0.3, n=50) is None  # the window starts over
    m2 = RealCuspMonitor(replan_phases=REPLAN)
    held = drive(m2, 1.0, Trk(remaining=0.3), lambda k: 0.3)
    tick(m2, held + 0.02, Trk(remaining=0.3), cmd(progress=0.3))  # a later monitor tick: the stop stands
    m2.withdraw_new_stall()
    assert m2.stop is not None
    m3 = RealCuspMonitor(replan_phases=REPLAN)  # an off-path stop is never withdrawn
    tick(m3, 1.0, Trk(remaining=0.2), off())
    m3.withdraw_new_stall()
    assert m3.stop is not None


def test_a_cusp_no_progress_of_a_replan_phase_found_on_a_wait_tick_is_withdrawn_and_its_window_restarts():
    """Codex PR-b round 23 P2: near a cusp in a replan phase, a ``no_progress`` decided on a tick the loop turns into
    an independent wait is withdrawn like a mid-leg stall, and its 2 s window starts over; outside the replan phases
    the stop stays (the old behaviour)."""
    m, trk = RealCuspMonitor(replan_phases=REPLAN), Trk(remaining=0.04)
    for k in range(101):
        m.note_request(0.03, 0.0)
        if tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.58)).hold:
            break
    assert m.stop["reason"] == "no_progress"
    m.withdraw_new_stall()
    assert m.stop is None and m.records[-1].get("withdrawn") is True
    for k in range(1, 100):  # a fresh 2 s before the next stall
        m.note_request(0.03, 0.0)
        assert not tick(m, 3.0 + 0.02 * k, trk, cmd(progress=0.58)).hold
    m2 = RealCuspMonitor(replan_phases=REPLAN)
    for k in range(101):
        if tick(m2, 1.0 + 0.02 * k, trk, cmd(progress=0.58), phase="approach").hold:
            break
    m2.withdraw_new_stall()
    assert m2.stop is not None and m2.stop["reason"] == "no_progress"


def test_a_wait_seen_before_follow_cuts_the_cusp_window_of_a_replan_phase():
    """Codex PR-b round 23 P2: ``note_request(..., held=True)`` (a readiness wait or the obstacle side known before
    follow) restarts the cusp window too in a replan phase -- 4 s of such ticks then under 2 s free is no stall."""
    m, trk = RealCuspMonitor(replan_phases=REPLAN), Trk(remaining=0.04)
    for k in range(200):
        m.note_request(0.0, 0.0, held=True)
        assert not tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.58)).hold
    for k in range(99):
        m.note_request(0.03, 0.0)
        assert not tick(m, 5.0 + 0.02 * k, trk, cmd(progress=0.58)).hold


def test_a_wait_found_after_follow_with_no_new_stall_still_restarts_the_windows():
    """Codex PR-b round 24 P2: the loop turning a tick into a wait after follow (``withdraw_new_stall``) restarts an
    open window even when that tick decided no stall -- the next free tick does not stall at once; a stop held from
    an earlier tick stays."""
    m, trk = RealCuspMonitor(replan_phases=REPLAN), Trk(remaining=0.04)
    for k in range(99):  # 1.96 s of no progress near the cusp: not yet a stall
        m.note_request(0.03, 0.0)
        assert not tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.58)).hold
    m.withdraw_new_stall()  # this tick became a wait (a late tick_slow)
    for k in range(99):
        m.note_request(0.03, 0.0)
        assert not tick(m, 3.0 + 0.02 * k, trk, cmd(progress=0.58)).hold
    m2 = RealCuspMonitor(replan_phases=REPLAN)
    held = drive(m2, 1.0, Trk(remaining=0.3), lambda k: 0.3, n=99)
    assert held is None
    m2.withdraw_new_stall()
    assert drive(m2, 3.0, Trk(remaining=0.3), lambda k: 0.3, n=99) is None  # the mid window restarted too


# 8.1 (docs/plans/2026-12-08-real-leg-end-creep.md): a hold decided by the leg end's slack is not the obstacle side's.
# Standing on it (or creeping under 1 cm between such holds) for END_HOLD_S near a cusp or inside the final leg's end
# window is a stop -- the loop's stand then asks the stop replan or ends, as for any stall (keep_81_f4: 520 s held).


def end_hold_ticks(m, trk, t0, n, progress=0.58, step=0.0, hold_every=1, phase="transport"):
    r = None
    for k in range(n):
        m.note_obstacle(False, end_hold=(k % hold_every == 0))
        r = tick(m, t0 + 0.02 * k, trk, cmd(progress=progress + step * k, speed=0.0), phase=phase)
        if r.hold:
            return r, k
    return r, None


def test_standing_on_end_holds_near_a_cusp_for_five_seconds_is_a_stop():
    from forklift_core.live.real_cusp import END_HOLD_S

    m, trk = RealCuspMonitor(replan_phases=("transport", "return_home")), Trk(remaining=0.002)
    r, k = end_hold_ticks(m, trk, 1.0, int(END_HOLD_S / 0.02) + 5)
    assert r.hold and k is not None and 0.02 * k >= END_HOLD_S - 1e-9 and 0.02 * k < END_HOLD_S + 0.05
    assert m.stop["reason"] == "no_progress" and m.stop["end_hold"] is True


def test_holds_between_short_creeps_without_a_centimetre_still_stop():
    """Codex 8.1 r2 P2-3: a short DRIVE between holds does not restart the watch -- only 1 cm of progress does."""
    m, trk = RealCuspMonitor(replan_phases=("transport",)), Trk(remaining=0.004)
    r, k = end_hold_ticks(m, trk, 1.0, 400, step=0.00001, hold_every=8)  # 0.5 mm/s, one hold in eight ticks
    assert r.hold and m.stop["reason"] == "no_progress"


def test_a_centimetre_of_progress_restarts_the_watch():
    m, trk = RealCuspMonitor(replan_phases=("transport",)), Trk(remaining=0.03)
    r, k = end_hold_ticks(m, trk, 1.0, 400, step=0.00005)  # 2.5 mm/s: 1 cm every 4 s
    assert k is None and not r.hold


def test_end_holds_in_the_final_legs_end_window_are_an_end_stall():
    m, trk = RealCuspMonitor(replan_phases=("return_home",)), Trk(remaining=0.003, cusp=False)
    r, k = end_hold_ticks(m, trk, 1.0, 300, phase="return_home")
    assert r.hold and m.stop["reason"] == "end_stall" and m.stop["end_hold"] is True


def test_an_obstacle_stand_or_no_end_hold_for_five_seconds_drops_the_watch():
    m, trk = RealCuspMonitor(replan_phases=("transport",)), Trk(remaining=0.002)
    end_hold_ticks(m, trk, 1.0, 100)  # 2 s of end holds
    m.note_obstacle(True)
    for k in range(300):  # 6 s of an obstacle's stand
        assert not tick(m, 3.0 + 0.02 * k, trk, cmd(progress=0.58, speed=0.0)).hold
    r, k = end_hold_ticks(m, trk, 9.0, 200)  # a fresh watch: nothing before 5 s
    assert k is None and not r.hold


def test_a_new_leg_drops_the_end_watch():
    m = RealCuspMonitor(replan_phases=("transport",))
    end_hold_ticks(m, Trk(remaining=0.002), 1.0, 200)
    r, k = end_hold_ticks(m, Trk(leg=1, remaining=0.002), 5.0, 100)
    assert k is None and not r.hold


def test_a_cusp_pending_on_the_watchs_last_tick_is_judged_as_one():
    """Codex 8.1 impl round 1 P2-4: the tracker's cusp judgement (``cusp_pending``) on the tick the end watch expires
    is the cusp's own stop -- the loop may release it to the next leg -- not a ``no_progress`` that spends a replan."""
    from forklift_core.live.real_cusp import END_HOLD_S

    m, trk = RealCuspMonitor(replan_phases=("transport", "return_home")), Trk(remaining=0.008)
    n = int(END_HOLD_S / 0.02)
    r, k = end_hold_ticks(m, trk, 1.0, n - 1)
    assert k is None and not r.hold
    m.note_obstacle(False, end_hold=True)
    r = tick(m, 1.0 + 0.02 * n, trk, pending(progress=0.581))  # under 1 cm since the watch began
    assert r.hold and m.stop["reason"] == "cusp_pending", m.stop


def test_a_stall_on_a_halved_swing_leg_gives_the_leg_back_its_creep_once_then_stops():
    """docs/plans/2026-12-18-swing-creep.md (lead 2026-12-18): the first stall the watch would stop on a leg whose creep
    was halved asks the core to give that leg its creep back (``swing_release`` True) -- no stop, the window starts
    again; the same stall after it is the stop it always was."""
    asked = []

    def release(now_s, phase, tracker, by="stall_watch", since_s=None):
        asked.append((round(now_s, 2), phase, int(tracker.leg_index), by))
        return by == "stall_watch" and [a[3] for a in asked].count("stall_watch") == 1

    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=release)
    held = drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3, n=400)
    asked = [a for a in asked if a[3] == "stall_watch"]  # (the no-motion run asks too: refused here)
    assert asked[0] == (3.0, "transport", 0, "stall_watch")
    assert [r["t"] >= asked[0][0] + 2.0 - 1e-9 for r in m.records] == [True]  # no stop recorded at the release
    assert held is not None and held - asked[0][0] >= 2.0 - 1e-9  # a whole window again before the stop
    assert m.stop["reason"] == "stalled" and len(asked) == 2


def test_an_end_stall_on_a_halved_leg_is_given_back_too_and_a_refusal_stops_as_before():
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: True)
    assert drive(m, 1.0, Trk(remaining=0.03, cusp=False), lambda k: 0.97, speed=0.045, n=110) is None
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: False)
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3) is not None and m.stop["reason"] == "stalled"


def test_no_release_is_asked_for_an_off_path_a_failure_or_a_cusp_no_progress():
    asked = []
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: asked.append(a) or True)
    assert tick(m, 1.0, Trk(remaining=0.2), off()).hold and m.stop["reason"] == "off_path"
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: asked.append(a) or True)
    assert drive(m, 1.0, Trk(remaining=0.04), lambda k: 0.58) is not None and m.stop["reason"] == "no_progress"
    assert asked == []


def test_a_release_taken_on_a_tick_whose_stall_is_withdrawn_is_cancelled_too():
    """Codex impl round 1 P2-3: the loop turning this tick's output into a wait withdraws the stall decided on it --
    a release the watch took on that same tick is withdrawn with it (``swing_cancel``), an older one is not."""
    cancelled = []
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: True, swing_cancel=lambda: cancelled.append(1))
    trk = Trk(remaining=0.3)
    k = 0
    while not cancelled and k < 200:
        m.note_request(0.03, 0.3)
        tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.3))
        if m.released_this_tick():
            m.withdraw_new_stall()
        k += 1
    assert cancelled == [1] and m.stop is None
    m.withdraw_new_stall()  # a later withdrawal: nothing released on its tick
    assert cancelled == [1]


def test_a_leg_whose_wheels_do_not_move_across_the_loops_waits_is_asked_about_by_the_no_motion_run():
    """Codex impl rounds 1-2 (P2-1, P2-2): a held tick every fifth (a snapshot wait) restarts the stall window, so it
    never judges; the run sums the confirmed drive across them against the raw odometry -- 3 cm sent (2.5 s at
    0.015 m/s with the waits) and no travel asks ``no_motion``, and a release restarts the stall window once."""
    asked = []
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: asked.append(a) or True)
    trk = Trk(remaining=0.3)
    k = 0
    while not asked and k < 300:
        m.note_request(0.0 if k % 5 == 4 else 0.015, 0.3, held=k % 5 == 4)
        tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.3))
        k += 1
    assert asked and asked[0][3] == "no_motion" and 2.4 <= asked[0][0] - 1.0 <= 2.6
    assert m.released_this_tick() and m.stop is None


def test_a_leg_that_moves_or_stands_for_an_obstacle_is_not_asked_about():
    asked = []
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: asked.append(a) or True)
    trk = Trk(remaining=0.3)
    for k in range(300):  # it travels what it is sent
        m.note_request(0.015, 0.3 + 0.015 * 0.02 * k)
        tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.3 + 0.015 * 0.02 * k))
    m2 = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: asked.append(a) or True)
    m2.note_obstacle(True)
    for k in range(300):
        m2.note_request(0.015, 0.3)
        tick(m2, 1.0 + 0.02 * k, trk, cmd(progress=0.3))
    assert asked == []


def test_the_wiring_passes_both_asks_whole_to_the_core_and_nothing_when_off():
    """Codex impl round 3 P1-1: the run's calls take what the monitor gives (the reason and where its window began);
    with the option off there are none -- the monitor asks nothing."""
    from forklift_core.live.real_cusp import swing_hooks

    got = []
    core = SimpleNamespace(swing_creep_release=lambda *a: got.append(a) or False, swing_creep_cancel=lambda: None)
    assert swing_hooks(lambda: core, False) == {}
    m = RealCuspMonitor(replan_phases=REPLAN, **swing_hooks(lambda: core, True))
    assert drive(m, 1.0, Trk(remaining=0.3), lambda k: 0.3) is not None and m.stop["reason"] == "stalled"
    assert [(a[3], round(a[4], 2)) for a in got] == [("no_motion", 1.0), ("stall_watch", 1.0)]
    m.withdraw_new_stall()


def test_the_layers_snapshot_wait_does_not_start_the_no_motion_run_over():
    """Codex impl round 3 P2-1: the snapshot wait is a zero limit (an owned stand to the stall window) -- told apart
    (``waiting``), the run goes on across it; a real obstacle's stand starts it over."""
    asked = []
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: asked.append(a) or True)
    trk = Trk(remaining=0.3)
    for k in range(300):
        wait = k % 5 == 4
        m.note_request(0.0 if wait else 0.015, 0.3, held=wait)
        m.note_obstacle(wait, waiting=wait)
        tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.3))
        if asked:
            break
    assert asked and asked[0][3] == "no_motion"
    asked.clear()
    m = RealCuspMonitor(replan_phases=REPLAN, swing_release=lambda *a: asked.append(a) or True)
    for k in range(300):
        wait = k % 5 == 4
        m.note_request(0.0 if wait else 0.015, 0.3, held=wait)
        m.note_obstacle(wait)
        tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.3))
    assert asked == []

def test_a_window_phase_restarts_its_cusp_window_on_a_wait_and_withdraws_a_same_tick_no_progress():
    """2026-12-18 (approach stop replan, Codex plan r1 P2-3): the real A approach's cusp window restarts on a known
    wait and a ``no_progress`` decided on a tick the loop turned into a wait is withdrawn, as a replan phase's; without
    ``window_phases`` the approach keeps PR-a's window (the wait does not restart it)."""
    m, trk = RealCuspMonitor(replan_phases=REPLAN, window_phases=("approach",)), Trk(remaining=0.04)
    for k in range(200):
        m.note_request(0.0, 0.0, held=True)
        assert not tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.58), phase="approach").hold
    for k in range(99):
        m.note_request(0.03, 0.0)
        assert not tick(m, 5.0 + 0.02 * k, trk, cmd(progress=0.58), phase="approach").hold
    assert m.replan_phases == REPLAN  # the stop order of the replan phases stays theirs
    old = RealCuspMonitor(replan_phases=REPLAN)
    held = [tick(old, 1.0 + 0.02 * k, trk, cmd(progress=0.58), phase="approach").hold
            for k in range(200) if old.note_request(0.0, 0.0, held=True) is None]
    assert any(held)  # PR-a's approach: the waits do not restart the window
    m2, trk2 = RealCuspMonitor(replan_phases=REPLAN, window_phases=("approach",)), Trk(remaining=0.04)
    out = None
    for k in range(200):
        m2.note_request(0.03, 0.0)
        out = tick(m2, 1.0 + 0.02 * k, trk2, cmd(progress=0.58), phase="approach")
        if out.hold:
            break
    assert m2.stop["reason"] == "no_progress"
    m2.withdraw_new_stall()  # the stop's own tick turned into a wait
    assert m2.stop is None and m2.records[-1]["withdrawn"] is True


def test_the_window_phase_follows_its_gate():
    """Codex impl r2 P2: the approach's window restart only while ``window_open`` says the replan is open (an A
    approach before the lead with the option on); closed, the approach keeps PR-a's window and stop."""
    gate = {"open": False}
    m, trk = RealCuspMonitor(replan_phases=REPLAN, window_phases=("approach",), window_open=lambda: gate["open"]), \
        Trk(remaining=0.04)
    held = [tick(m, 1.0 + 0.02 * k, trk, cmd(progress=0.58), phase="approach").hold
            for k in range(200) if m.note_request(0.0, 0.0, held=True) is None]
    assert any(held)  # closed: as PR-a
    gate["open"] = True
    m2 = RealCuspMonitor(replan_phases=REPLAN, window_phases=("approach",), window_open=lambda: gate["open"])
    for k in range(200):
        m2.note_request(0.0, 0.0, held=True)
        assert not tick(m2, 1.0 + 0.02 * k, trk, cmd(progress=0.58), phase="approach").hold


# --- docs/plans/2026-12-26-stand-at-a-legs-end.md --------------------------------------------------------------------
class BoundTrk(Trk):
    config = TrackerConfig(cusp_position_tolerance_m=0.03, cusp_yaw_tolerance_rad=0.05)


def near(m, trk, seconds, t0=1.0, *, pos=0.02, yaw=0.01, travel=lambda s: 0.0, phase="transport", speed=0.02, held=False,
         every=None):
    """Ticks at 50 Hz with the wheels ``travel(s)`` m on after ``s`` s; the time of the stop's tick, None if none."""
    raw = TrackingCommand(speed, 0.0, "tracking", 0.58, 0, pos, yaw, at_cusp=True)
    for k in range(round(seconds * 50) + 1):
        s = 0.02 * k
        m.note_request(speed, 5.0 + travel(s), held=held)
        if every is not None:
            every(k)
        tick(m, t0 + s, trk, raw, phase)
        if m.stop is not None:
            return s
    return None


def rolled(m, trk, phase="transport"):
    """The leg driven for 5 cm before its end is near."""
    left, trk._remaining = trk._remaining, 0.2
    assert near(m, trk, 0.5, 0.0, travel=lambda s: 0.1 * s - 0.05, phase=phase) is None
    trk._remaining = left


def stood_monitor(open_=lambda phase: True, **k):
    return RealCuspMonitor(replan_phases=REPLAN, window_phases=("approach",), stood_open=open_, **k)


@pytest.mark.parametrize("phase, cusp, reason", [("transport", True, "no_progress"), ("return_home", False, "end_stall"),
                                                 ("approach", True, "no_progress")])
def test_wheels_that_stand_within_the_acceptance_of_the_legs_end_are_a_stop_at_once(phase, cusp, reason):
    m, trk = stood_monitor(), BoundTrk(remaining=0.018, cusp=cusp)
    rolled(m, trk, phase)
    s = near(m, trk, 3.0, phase=phase)
    assert s is not None and 0.5 <= s <= 0.6
    assert m.stop["reason"] == reason and m.stop["stood"] is True


def test_not_while_they_roll_nor_on_a_leg_not_begun_nor_before_an_obstacle_nor_where_the_core_replans():
    trk = BoundTrk(remaining=0.018)
    m = stood_monitor()
    rolled(m, trk)
    assert near(m, trk, 1.5, travel=lambda s: 0.003 * s) is None  # 1.5 mm in half a second
    m = stood_monitor()  # a short leg's start: its wheels have not turned yet
    assert near(m, trk, 1.5) is None
    for kw in ({"held": True}, {"every": lambda k: m.note_obstacle(True)}):
        m = stood_monitor()
        rolled(m, trk)
        assert near(m, trk, 1.5, **kw) is None
    for open_ in (None, lambda phase: phase != "transport"):
        m = stood_monitor(open_)
        rolled(m, trk)
        s = near(m, trk, 3.0)
        assert s is not None and s >= 2.0 and not m.stop["stood"]


def test_short_holds_at_the_legs_end_do_not_put_it_off():
    m, trk = stood_monitor(), BoundTrk(remaining=0.018)
    rolled(m, trk)
    s = near(m, trk, 3.0, every=lambda k: m.note_obstacle(False, end_hold=k % 7 < 3))
    assert s is not None and s <= 0.6


def test_wheels_that_have_just_begun_to_turn_do_not_stand():
    """Codex P2: 0.4 mm on the half second's last tick (2 cm/s) is under the half millimetre, and no stand."""
    m, trk = stood_monitor(), BoundTrk(remaining=0.018)
    rolled(m, trk)
    assert near(m, trk, 1.4, travel=lambda s: 0.02 * max(0.0, s - 0.46)) is None


@pytest.mark.parametrize("cusp, reason", [(True, "no_progress"), (False, "end_stall")])
def test_wheels_turning_at_the_windows_end_go_on_where_rolling_brings_the_truck_in(cusp, reason):
    """3.05 cm off, 2.9 of them along the way: the wheels had just begun to turn as the 2 s ended (UBAI 1176741, 462 s)."""
    slow = lambda s: 0.004 * max(0.0, s - 1.9)  # noqa: E731
    m, trk = stood_monitor(), BoundTrk(remaining=0.029, cusp=cusp)
    rolled(m, trk)
    assert near(m, trk, 3.0, pos=0.0305, travel=slow) is None
    for wait in (None, 150):  # never in: at most the stall window and ROLL_MORE_S, whatever waits fall in between
        m = stood_monitor()
        rolled(m, trk)
        s = near(m, trk, 12.0, pos=0.0305, travel=slow,
                 every=lambda k: wait and k and k % wait == 0 and (m.note_obstacle(True), m._clear_mid()) or m.note_obstacle(False))
        assert s is not None and s <= 7.3 and m.stop["reason"] == reason and not m.stop["stood"]


@pytest.mark.parametrize("pos, yaw, turning", [(0.0305, 0.01, 0.0), (0.037, 0.01, 0.004), (0.0305, 0.06, 0.004)])
def test_a_stand_no_rolling_brings_in_is_judged_after_two_seconds_as_before(pos, yaw, turning):
    """Wheels held fast are not pushed longer (Codex P2); nor is a truck off to the side or turned."""
    m, trk = stood_monitor(), BoundTrk(remaining=0.0207)
    rolled(m, trk)
    s = near(m, trk, 7.0, pos=pos, yaw=yaw, travel=lambda s: turning * max(0.0, s - 1.9))
    assert s is not None and 2.0 <= s <= 2.2


def test_a_stood_stops_own_zero_request_does_not_withdraw_it():
    m, trk = stood_monitor(), BoundTrk(remaining=0.018)
    rolled(m, trk)
    assert near(m, trk, 3.0) is not None and m.new_end_stall() is True


def test_the_wheels_are_asked_to_roll_on_until_the_next_leg_is_found_to_go_from_here():
    """A stop 0.5 s into the stand cut off wheels about to break loose, and then waited for the core's check (UBAI 1177273:
    3.9 s a stand, no better than 4.2 s before): the check runs first (``standing``), the leg still being driven."""
    done, seen = {"at": 1.2}, []
    clock = {"s": 0.0}
    m, trk = stood_monitor(stood_checked=lambda: clock["s"] >= done["at"]), BoundTrk(remaining=0.018)
    rolled(m, trk)

    def every(k):
        clock["s"] = 0.02 * k
        seen.append(m.standing)
    s = near(m, trk, 3.0, every=every)
    assert s == pytest.approx(1.2) and m.stop["stood"] is True and m.standing is False
    assert 0.2 <= 0.02 * seen.index(True) <= 0.3  # the core looks from the first moments of the stand on
    done["at"] = 9.0  # never found: the window, as before
    m = stood_monitor(stood_checked=lambda: False)
    rolled(m, trk)
    s = near(m, trk, 3.0)
    assert 2.0 <= s <= 2.2 and not m.stop["stood"]
    m, trk = stood_monitor(stood_checked=lambda: False), BoundTrk(remaining=0.018, cusp=False)  # a final end: no next leg
    rolled(m, trk, "return_home")
    assert near(m, trk, 3.0, phase="return_home") <= 0.6
