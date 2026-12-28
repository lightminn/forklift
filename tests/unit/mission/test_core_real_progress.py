"""#23 C2 (docs/plans/2026-12-07-real-return-progress.md): on the real transport core, in transport and return_home,
60 s of work time without a metre of progress and a tracking time past its limit are warnings, not the mission's end;
other phases and the Isaac path keep the end."""

import math
from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest
from test_core_permission import REAR, make

from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig
from forklift_core.mission.core import PROGRESS_LIMIT_S


def real(core, calls):
    core.options.real_transport_core = True
    core.hooks.warn = lambda t, kind, values, key=None: calls.append(("warn", (t, kind, key), dict(values)))
    for tracker in core.trackers.values():
        if not hasattr(tracker, "here_to_goal_m"):
            tracker.here_to_goal_m = lambda tracker=tracker: tracker.remaining_to_goal_m()
    return core


def warns(calls, kind):
    return [c for c in calls if c[0] == "warn" and c[1][1] == kind]


@pytest.mark.parametrize("phase", ["return_home", "transport"])
def test_no_progress_is_a_warning_and_a_restart_on_the_real_core(phase):
    core, obstacle, _, calls = make(phase, limit=(0.5, "ok"))
    real(core, calls)
    core.permission(10.0, REAR, 0.0, 0.3, False, None)
    assert obstacle["progress"]["since_s"] == 10.0
    core.permission(70.0, REAR, 0.0, 0.3, False, None)
    assert not warns(calls, "progress_stalled")
    core.permission(70.1, REAR, 0.0, 0.3, False, None)  # 60.1 s without a metre: warned, not ended
    w = warns(calls, "progress_stalled")
    assert len(w) == 1 and w[0][1][2] == (phase, 10.0)
    assert w[0][2]["phase"] == phase and w[0][2]["best_m"] == 5.0 and w[0][2]["remaining_m"] == 5.0
    assert w[0][2]["since_s"] == 10.0 and w[0][2]["stalled_s"] == pytest.approx(60.1)
    assert obstacle["progress"] == {"phase": phase, "best_m": 5.0, "since_s": 70.1}  # the watch from now
    assert core.stop_need is None and core.stop_replans_used == 0  # no replan asked from the warning
    core.permission(130.1, REAR, 0.0, 0.3, False, None)
    assert len(warns(calls, "progress_stalled")) == 1
    core.permission(130.2, REAR, 0.0, 0.3, False, None)  # another 60 s: a second warning with its own key
    w = warns(calls, "progress_stalled")
    assert len(w) == 2 and w[1][1][2] == (phase, 70.1)
    assert all(c[1][0] for c in calls if c[0] == "require")


@pytest.mark.parametrize("phase", ["approach", "observe"])
def test_the_phases_near_the_pallet_keep_the_end_on_the_real_core(phase):
    core, obstacle, _, calls = make(phase, limit=(0.5, "ok"))
    real(core, calls)
    core.permission(10.0, REAR, 0.0, 0.3, False, None)
    with pytest.raises(RuntimeError, match=f"obstacle_no_progress in {phase}"):
        core.permission(70.1, REAR, 0.0, 0.3, False, None)


def near(phase="approach"):
    """A real core near the pallet whose truck stands ``left[0]`` m of path before its goal; the follower's own
    progress (``remaining_to_goal_m``) never goes back."""
    core, _, _, calls = make(phase, limit=(0.5, "ok"))
    real(core, calls)
    left, best = [5.0], [5.0]

    def remaining():
        best[0] = min(best[0], left[0])
        return best[0]
    core.trackers[phase].remaining_to_goal_m = remaining
    core.trackers[phase].here_to_goal_m = lambda: left[0]
    return core, calls, left


def drive(core, left, track, until):
    """Tick once a second along ``track`` (time -> metres gone, held between its points)."""
    for t in range(int(until) + 1):
        gone = [m for s, m in track if s <= t]
        left[0] = 5.0 - (gone[-1] if gone else 0.0)
        core.permission(float(t), REAR, 0.0, 0.3, False, None)


@pytest.mark.parametrize("phase", ["approach", "insert"])
def test_a_slow_approach_goes_on_and_one_standing_for_a_minute_ends(phase):
    """Lead 2026-12-17: 5 cm nearer in the last 60 s is a slow truck, warned; less is a standing one, the end."""
    core, calls, left = near(phase)
    core.permission_acting = lambda: (True, False)  # the insert is watched where its own check acts (pocket check)
    drive(core, left, [(50, 0.06)], 109)
    w = warns(calls, "progress_stalled")
    assert len(w) == 1 and w[0][1][0] == 61.0 and w[0][2]["phase"] == phase
    assert w[0][2]["remaining_m"] == pytest.approx(4.94)
    with pytest.raises(RuntimeError, match=f"obstacle_no_progress in {phase}"):
        core.permission(110.0, REAR, 0.0, 0.3, False, None)  # the pose of 50 s, a minute ago


def test_the_last_minute_alone_is_judged():  # Codex P2-1: 5 cm at 50 s, 9 cm at 55 s, 10 cm at 105 s
    core, calls, left = near()
    track = [(50, 0.05), (55, 0.09), (105, 0.10)]
    drive(core, left, track, 110)
    assert len(warns(calls, "progress_stalled")) == 1
    core, calls, left = near()
    with pytest.raises(RuntimeError, match="obstacle_no_progress in approach"):
        drive(core, left, track, 117)


def test_a_way_gone_and_given_back_is_no_progress():  # Codex P2-2
    core, calls, left = near()
    with pytest.raises(RuntimeError, match="obstacle_no_progress in approach"):
        drive(core, left, [(20, 0.06), (30, 0.0)], 62)
    assert not warns(calls, "progress_stalled")


def test_a_correction_moves_no_truck_that_stands_before_a_blocked_way():  # Codex round 2 P2-1
    core, obstacle, _, calls = make("approach", limit=(0.0, "occupied"), velocity=(0.0, 0.0))
    real(core, calls)
    core._blocked_tick = lambda *a, **k: None
    left = [5.0]
    core.trackers["approach"].here_to_goal_m = lambda: left[0]
    with pytest.raises(RuntimeError, match="obstacle_no_progress in approach: blocked"):
        for t in range(62):
            left[0] = 5.0 if t < 30 else 4.94  # the applied SLAM correction, the wheels at rest
            core.permission(float(t), REAR, 0.0, 0.3, False, None)
            if t == 40:
                assert core.blocked_wait(40.0)["since_s"] == 40.0
    assert t == 61


def test_a_truck_creeping_between_blocked_looks_is_not_standing():
    core, obstacle, _, calls = make("approach", limit=(0.0, "occupied"), velocity=(0.1, 0.0))
    real(core, calls)
    core._blocked_tick = lambda *a, **k: None
    core.trackers["approach"].here_to_goal_m = lambda: 5.0 - 0.002 * now[0]
    now = [0]
    for now[0] in range(80):
        core.permission(float(now[0]), REAR, 0.0, 0.3, False, None)
    assert len(warns(calls, "progress_stalled")) == 1


def test_a_short_correction_is_compared_with_the_very_pose_a_minute_ago():  # Codex round 2 P2-2
    core, calls, left = near()
    for k in range(int(71 / 0.02)):
        t = round(k * 0.02, 2)
        fix = 0.06 if 9.99 <= t < 10.1 or 69.99 <= t < 70.09 else 0.0
        left[0] = 5.0 - fix - min(0.08, max(0.0, (t - 30.0) * 0.08))
        core.permission(t, REAR, 0.0, 0.3, False, None)


def test_the_wait_before_a_blocked_way_is_told_with_its_limit_while_it_lasts():
    core, obstacle, _, calls = make("approach", limit=(0.0, "occupied"), velocity=(0.0, 0.0))
    real(core, calls)
    core._blocked_tick = lambda *a, **k: None
    core.permission(10.0, REAR, 0.0, 0.3, False, None)
    assert core.blocked_wait(11.0) is None  # a short stand is not told
    core.permission(32.0, REAR, 0.0, 0.3, False, None)
    assert core.blocked_wait(32.0) == {"phase": "approach", "since_s": 22.0, "limit_s": 60.0}
    assert core.blocked_wait(32.5) is not None and core.blocked_wait(33.5) is None  # a tick or two without the word
    core.permission(69.9, REAR, 0.0, 0.3, False, None)
    with pytest.raises(RuntimeError, match="obstacle_no_progress in approach: blocked"):
        core.permission(70.1, REAR, 0.0, 0.3, False, None)


def test_a_covered_lidar_is_waited_for_and_the_truck_goes_on_by_itself():
    """Lead 2026-12-24: no beam from where the map has a wall -- the stand is told and not counted; the limits run
    again once the beams are back."""
    core, obstacle, _, calls = make("approach", limit=(0.0, "unknown"), velocity=(0.0, 0.0))
    real(core, calls)
    core._blocked_tick = lambda *a, **k: None
    shut = [(8, 9)]
    obstacle["layer"].shut_hold = lambda way: shut[0]
    core.trackers["approach"].here_to_goal_m = lambda: 5.0
    core.tracking_limit = lambda t: 30.0
    for t in range(200):
        core.permission(float(t), REAR, 0.0, 0.3, False, None)
    core.tracking_time(199.0)
    w = warns(calls, "lidar_covered")
    assert len(w) == 1 and w[0][2] == {"phase": "approach", "sectors": [8, 9]}
    assert core.covered_wait(199.0) == {"phase": "approach", "since_s": 199.0, "sectors": [8, 9]}
    shut[0] = ()
    for t in range(200, 259):
        core.permission(float(t), REAR, 0.0, 0.3, False, None)
    assert core.covered_wait(258.0) is None
    with pytest.raises(RuntimeError, match="obstacle_no_progress in approach"):
        for t in range(259, 262):  # still held, by something else: a minute from the beams' return
            core.permission(float(t), REAR, 0.0, 0.3, False, None)


def test_a_covered_lidar_behind_another_reason_is_not_the_wait():
    core, obstacle, _, calls = make("approach", limit=(0.0, "occupied"), velocity=(0.0, 0.0))
    real(core, calls)
    core._blocked_tick = lambda *a, **k: None
    obstacle["layer"].shut_hold = lambda way: (8,)
    core.permission(10.0, REAR, 0.0, 0.3, False, None)
    core.permission(20.0, REAR, 0.0, 0.3, False, None)
    assert core.covered_wait(20.0) is None and not warns(calls, "lidar_covered")


def test_a_truck_driving_waits_for_nothing_and_a_blocked_transport_has_no_limit():
    for phase, limit in (("approach", (0.5, "ok")), ("transport", (0.0, "occupied"))):
        core, _, _, calls = make(phase, limit=limit, velocity=(0.0, 0.0))
        real(core, calls)
        core._blocked_tick = lambda *a, **k: None
        for k in range(41):
            core.permission(10.0 + 0.5 * k, REAR, 0.0, 0.3, False, None)
        # the transport and the return do not end on it: told without a limit (docs/plans/2026-12-25-return-in-narrow.md 3)
        want = None if phase == "approach" else {"phase": phase, "since_s": 20.0, "limit_s": None, "tries": 0,
                                                 "why": "occupied"}
        assert core.blocked_wait(30.0) == want, phase


def test_off_the_real_core_no_progress_still_ends_the_return():
    core, obstacle, _, calls = make("return_home", limit=(0.5, "ok"))
    core.hooks.warn = lambda *a, **k: calls.append(("warn", a, k))
    core.permission(10.0, REAR, 0.0, 0.3, False, None)
    with pytest.raises(RuntimeError, match="obstacle_no_progress in return_home"):
        core.permission(70.1, REAR, 0.0, 0.3, False, None)
    assert not [c for c in calls if c[0] == "warn"]


def timing(phase, *, real_core=True, limit=30.0):
    core, _, _, calls = make(phase)
    if real_core:
        real(core, calls)
    core.hooks.dump_tracking = lambda *a: calls.append(("dump", a, {}))
    core.tracking_limit = lambda t: limit
    core.ms.last_tracking = SimpleNamespace(position_error_m=0.02, yaw_error_rad=0.01)
    core.trackers[phase].here_to_goal_m = core.trackers[phase].remaining_to_goal_m
    return core, calls


def test_a_return_past_its_tracking_time_is_warned_at_each_multiple_of_the_limit():
    core, calls = timing("return_home")
    core.ms.phase_started = 5.0
    core.tracking_time(34.9)
    assert not warns(calls, "tracking_slow")
    core.tracking_time(35.0)
    core.tracking_time(36.0)
    w = warns(calls, "tracking_slow")
    assert len(w) == 1 and w[0][1][2] == ("return_home", 5.0, 1)
    assert w[0][2]["elapsed_s"] == pytest.approx(30.0) and w[0][2]["limit_s"] == 30.0
    core.tracking_time(65.0)
    w = warns(calls, "tracking_slow")
    assert len(w) == 2 and w[1][1][2] == ("return_home", 5.0, 2)
    assert core.ms.phase_started == 5.0  # never moved


def test_a_restart_of_the_tracking_clock_restarts_the_warning_count_under_a_new_key():
    core, calls = timing("return_home")
    core.ms.phase_started = 5.0
    core.tracking_time(36.0)
    core.ms.phase_started = 40.0  # a replan installed a new path
    core.tracking_time(69.0)
    assert len(warns(calls, "tracking_slow")) == 1
    core.tracking_time(70.0)
    w = warns(calls, "tracking_slow")
    assert len(w) == 2 and w[1][1][2] == ("return_home", 40.0, 1)


def test_the_tracking_warning_runs_on_the_work_clock():
    core, calls = timing("transport")
    core.ms.phase_started = 0.0
    core.commands.work_elapsed = lambda since, t: (t - since) - 20.0  # a 20 s stand off the work clock
    core.tracking_time(45.0)
    assert not warns(calls, "tracking_slow")
    core.tracking_time(50.0)
    assert len(warns(calls, "tracking_slow")) == 1


def test_off_the_real_core_the_tracking_time_still_ends_the_mission():
    core, calls = timing("return_home", real_core=False)
    core.ms.phase_started = 0.0
    core.tracking_time(29.9)
    with pytest.raises(RuntimeError, match="Tracking timeout in return_home"):
        core.tracking_time(30.0)
    assert [c[0] for c in calls if c[0] == "dump"] == ["dump"]


@pytest.mark.parametrize("phase", ["approach", "insert", "extract", "transport", "withdraw", "return_home"])
@pytest.mark.parametrize("nearer", [0.0, 1.0])
def test_on_the_real_core_no_phase_ends_by_its_time(phase, nearer):
    """The truck 2026-12-28 21:02 ("Tracking timeout in withdraw" on forks that were out already): told, and gone on. One
    that gets nowhere near the pallet is the no-progress watch's (``_near_goes_on``)."""
    core, calls = timing("approach")
    left = [2.0]
    core.ms.phase = phase
    core.trackers = {phase: SimpleNamespace(remaining_to_goal_m=lambda: left[0], here_to_goal_m=lambda: left[0])}
    core.ms.phase_started = 0.0
    for t in (1.0, 30.0, 60.0, 61.0, 300.0):
        core.tracking_time(t)
        left[0] -= nearer / 4
    assert [w[1][2] for w in warns(calls, "tracking_slow")] == [(phase, 0.0, k) for k in (1, 2, 3)]
    assert not [c for c in calls if c[0] == "dump"]


@pytest.mark.parametrize("held", [False, True])
def test_the_ticks_that_drove_nothing_are_not_the_followers_time(held):
    core, calls = timing("withdraw")
    core.ms.phase_started = 0.0
    core.blocked_stands = ()
    for k in range(0, 1000, 2):  # every other tick of the first 20 s stood
        core.note_stand(k * 0.02, (k + 1) * 0.02, held=held)
    for k in range(1000, 2000):  # and the next 20 s whole
        core.note_stand(k * 0.02, (k + 1) * 0.02, held=held)
    assert len(core.held_stands if held else core.own_stands) == 501
    core.tracking_time(40.0)
    core.tracking_time(59.9)
    assert not warns(calls, "tracking_slow")
    core.tracking_time(60.1)
    assert warns(calls, "tracking_slow")[0][2]["elapsed_s"] == pytest.approx(30.1, abs=1e-6)
    # what stood in the way of the forks is the no-progress watch's to see, the program's own waits are not
    assert core.docking_elapsed(0.0, 60.0) == pytest.approx(60.0 if held else 30.0, abs=1e-6)


def follower(poses_x):
    """A real follower on a straight insert of 0.30 m, after reading each of ``poses_x``."""
    xs = np.linspace(0.0, 0.30, 7)
    tracker = RearAxlePathTracker(np.column_stack([xs, 0 * xs, 0 * xs]), np.ones(7, dtype=int), np.zeros(7),
                                  TrackerConfig(cruise_speed_mps=0.06))
    return tracker, lambda x: tracker.update(np.array([x, 0.0, 0.0]), 0.05, 0.02)


@pytest.mark.parametrize("path, goes_on", [
    ([0.0, 0.05], True),  # exactly the bound
    ([0.0, 0.06, 0.0], False),  # there and back
    ([0.0, 0.06, -0.01], False),
    ([0.06, 0.06], False),  # it began there and stood
])
def test_going_on_is_the_net_way_along_the_path(path, goes_on):
    core, _ = timing("approach")
    core._near_trail = deque()
    tracker, read = follower(path)
    for i, x in enumerate(path):
        for _ in range(60):  # the projection walks on by the motion of a tick
            read(x)
        assert core._near_goes_on(1.0 + i, tracker.here_to_goal_m())
    assert core._near_goes_on(1.0 + PROGRESS_LIMIT_S, tracker.here_to_goal_m()) == goes_on


def test_the_way_gone_on_a_curve_does_not_depend_on_how_far_it_had_been():
    """Codex r3 P2: back from 120 mm to the same place read 50.5 mm, straight there 45.9 mm."""
    R, n = 0.7, 41
    a = np.linspace(0.0, 0.40 / R, n)
    poses = np.column_stack([R * np.sin(a), R * (1.0 - np.cos(a)), a])

    def here(*along):
        tracker = RearAxlePathTracker(poses, np.ones(n, dtype=int), np.full(n, 1.0 / R),
                                      TrackerConfig(cruise_speed_mps=0.06, max_curvature_inv_m=2.0))
        for s_ in along:
            th = s_ / R
            pose = np.array([R * math.sin(th), R * (1.0 - math.cos(th)), th])
            if s_ == along[-1]:
                pose[:2] += 0.045 * np.array([-math.sin(th), math.cos(th)])
            for _ in range(60):
                tracker.update(pose, 0.05, 0.02)
        return tracker.here_to_goal_m()

    assert here(0.0, 0.12, 0.046) == pytest.approx(here(0.0, 0.046), abs=5e-4)
