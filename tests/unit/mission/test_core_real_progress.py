"""#23 C2 (docs/plans/2026-12-07-real-return-progress.md): on the real transport core, in transport and return_home,
60 s of work time without a metre of progress and a tracking time past its limit are warnings, not the mission's end;
other phases and the Isaac path keep the end."""

from types import SimpleNamespace

import pytest
from test_core_permission import REAR, make


def real(core, calls):
    core.options.real_transport_core = True
    core.hooks.warn = lambda t, kind, values, key=None: calls.append(("warn", (t, kind, key), dict(values)))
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


@pytest.mark.parametrize("real_core,phase", [(False, "return_home"), (True, "approach")])
def test_elsewhere_the_tracking_time_still_ends_the_mission(real_core, phase):
    core, calls = timing(phase, real_core=real_core)
    core.ms.phase_started = 0.0
    core.tracking_time(29.9)
    with pytest.raises(RuntimeError, match=f"Tracking timeout in {phase}"):
        core.tracking_time(30.0)
    assert [c[0] for c in calls if c[0] == "dump"] == ["dump"]
