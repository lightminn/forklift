"""The real truck's slower creep while the steering swings in transport and return_home (docs/plans/2026-12-18-swing-
creep.md, off by default): a crept speed v becomes min(v, max(v / 2, 0.015 m/s)), its sign kept; nothing else changes."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.control.speed_chain import CREEP_FACTOR
from forklift_core.live.real_run import core_options
from forklift_core.mission.core import SWING_CREEP_FLOOR_MPS, MissionCore
from forklift_core.mission.state import MissionState
from forklift_core.plant.kinematics import RealKinematics
from forklift_core.plant.real_vehicle import load_real_vehicle

VEHICLE = Path(__file__).resolve().parents[3] / "config/real/vehicle.yaml"


def make(*, phase="transport", steering=0.0, on=True, slew=False, leg_left=1.0):
    kin = RealKinematics(load_real_vehicle(VEHICLE))
    warned = []
    rear = np.zeros(3)
    hooks = SimpleNamespace(steering_position=lambda: np.array([steering]), loaded=lambda: False,
                            warn=lambda t, kind, payload=None, key=None: warned.append((t, kind, payload, key)),
                            warned=warned, rear=lambda: rear, rear_now=rear)
    tracker = SimpleNamespace(_book={"serial": 1}, remaining_to_goal_m=lambda: 1.0, progress_m=lambda: 1.0, leg_index=0,
                              leg_remaining_m=lambda: leg_left)
    options = SimpleNamespace(command_accel_mps2=0.3, obstacle_act=slew, kinematics=kin,
                              **({"real_swing_creep": True} if on else {}))
    stopping = SimpleNamespace(permission=SimpleNamespace(config=SimpleNamespace(stopping=SimpleNamespace(decel_mps2=0.5))))
    core = MissionCore(MissionState(phase=phase, phase_started=0.0), state={"transitions": []},
                       obstacle={"layer": stopping} if slew else {},
                       slam=None, pocket={"check": None}, paths={}, trackers={phase: tracker},
                       geometry=SimpleNamespace(alignment_straight_m=0.5, delivery_straight_m=0.5),
                       settings={}, pallet_geometry=None, hooks=hooks, near=None, options=options)
    core.exit_prefix_m = lambda: 0.0
    core.scene_replan_allowed = lambda: False
    core.commands = SimpleNamespace(adopted_id="m1", mission_id="m1", status="running", queue=lambda *_: None)
    return core, kin


def speed(core, requested, curvature=-0.3, t=10.0):
    """The assembled wheel speed for a request steering far from where the steering stands (0 rad)."""
    out = core.assemble_command(t, 0.02, requested, curvature, 0.0, np.array([0.0]), *(False,) * 5)
    return out.drive.speed_mps


def test_off_keeps_the_quarter_creep():
    core, _ = make(on=False)
    assert speed(core, 0.12) == pytest.approx(0.12 * CREEP_FACTOR)


@pytest.mark.parametrize("phase", ["transport", "return_home"])
def test_on_halves_the_cruise_creep_in_the_carry_and_the_return(phase):
    core, _ = make(phase=phase)
    assert speed(core, 0.12) == pytest.approx(0.015)
    assert speed(core, -0.12) == pytest.approx(-0.015)  # the sign kept


def test_the_floor_bounds_the_half_and_a_creep_below_it_stays():
    core, _ = make()
    assert SWING_CREEP_FLOOR_MPS == 0.015
    assert speed(core, 0.08) == pytest.approx(0.015)  # 0.02 crept: half is 0.01, the floor 0.015
    assert speed(core, 0.05) == pytest.approx(0.05 * CREEP_FACTOR)  # 0.0125 crept: below the floor, as it was


@pytest.mark.parametrize("phase", ["approach", "insert", "extract", "withdraw"])
def test_other_phases_are_unchanged(phase):
    core, _ = make(phase=phase)
    assert speed(core, 0.12) == pytest.approx(0.12 * CREEP_FACTOR)


def test_a_steering_within_the_creep_threshold_is_unchanged():
    core, kin = make()
    near = kin.cfg.steering.curvature(0.02)  # 0.02 rad from where it stands: no creep at all
    assert speed(core, 0.12, curvature=near) == pytest.approx(0.12)


def test_the_run_option_adds_the_key_only_when_on():
    settings = {"drive_acceleration_mps2": 0.3}
    assert "real_swing_creep" not in core_options(settings, 0.2)
    assert core_options(settings, 0.2, swing_creep=True)["real_swing_creep"] is True


def test_a_stall_on_a_halved_leg_gives_that_leg_its_creep_back_once_with_a_warning():
    """Lead 2026-12-18: the stall watch asks first (``swing_creep_release``); a leg whose creep was halved within the
    stall window goes back to the quarter creep for the rest of that leg, with one warning on the next tick -- no stop,
    no end."""
    core, _ = make()
    trk = core.trackers["transport"]
    assert speed(core, 0.12, t=10.0) == pytest.approx(0.015)
    assert core.swing_creep_release(12.0, "transport", trk) is True
    assert core.hooks.warned == []  # the tick's pending decision
    assert speed(core, 0.12, t=12.02) == pytest.approx(0.12 * CREEP_FACTOR)  # the leg's creep back
    assert [w[1] for w in core.hooks.warned] == ["swing_creep_stalled"]
    assert core.hooks.warned[0][2]["leg"] == 0 and core.hooks.warned[0][2]["by"] == "stall_watch"
    assert core.hooks.warned[0][0] == 12.0 and core.hooks.warned[0][3] is not None
    assert core.swing_creep_release(14.1, "transport", trk) is False  # once a leg: the next stall stops
    trk.leg_index = 1  # a new leg halves again
    assert speed(core, 0.12, t=15.0) == pytest.approx(0.015)
    assert core.swing_creep_release(16.0, "transport", trk) is True
    speed(core, 0.12, t=16.02)
    assert len(core.hooks.warned) == 2 and core.hooks.warned[1][3] != core.hooks.warned[0][3]


def test_no_release_without_a_recent_halving_with_the_option_off_or_in_another_phase():
    core, _ = make()
    trk = core.trackers["transport"]
    assert core.swing_creep_release(12.0, "transport", trk) is False  # never halved on this leg
    assert speed(core, 0.12, t=10.0) == pytest.approx(0.015)
    assert core.swing_creep_release(13.0, "transport", trk) is False  # halved, but not within the 2 s window
    assert core.swing_creep_release(10.5, "return_home", trk) is False  # another phase's leg
    off, _ = make(on=False)
    speed(off, 0.12)
    assert off.swing_creep_release(10.5, "transport", off.trackers["transport"]) is False
    assert core.hooks.warned == [] and off.hooks.warned == []


def test_a_new_mission_starts_with_every_leg_halving_again():
    core, _ = make()
    trk = core.trackers["transport"]
    speed(core, 0.12, t=10.0)
    assert core.swing_creep_release(11.0, "transport", trk) is True
    core.commands.mission_id = "m2"
    assert speed(core, 0.12, t=20.0) == pytest.approx(0.015)


def test_the_real_run_halves_by_default_and_off_turns_it_off():
    """Lead 2026-12-18: on by default on the real truck (the run argument, the run paths and the header); ``off`` is the
    way to turn it off."""
    import sys

    from forklift_core.live.real_run import RunPaths

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import real_autonomy as tool

    assert RunPaths.__dataclass_fields__["swing_creep"].default == "on"
    base = ["--run", "--client", "real", "--device", "/dev/null"]
    assert tool.build_parser().parse_args(base).swing_creep == "on"
    assert tool.build_parser().parse_args(base + ["--swing-creep", "off"]).swing_creep == "off"


def test_the_mission_summary_counts_the_halved_legs_and_the_ones_given_back():
    core, _ = make()
    trk = core.trackers["transport"]
    assert core.swing_creep_summary("m1") is None  # nothing halved: nothing in the result
    speed(core, 0.12, t=10.0)
    speed(core, 0.12, t=10.02)
    core.swing_creep_release(11.0, "transport", trk)
    trk.leg_index = 1
    speed(core, 0.12, t=12.0)
    assert core.swing_creep_summary("m1") == {"legs": 2, "ticks": 3, "given_back": 1}
    assert core.swing_creep_summary("m2") is None  # another mission's


def test_a_halving_the_slew_swallowed_is_not_counted_and_not_given_back():
    """Codex impl round 1 P1-1: from a standstill the slew's 0.006 m/s steps are below the half -- the halving changed
    nothing, so it is not counted, and the stall watch's ask is refused (the stall stops as it would with it off)."""
    core, _ = make(slew=True)
    trk = core.trackers["transport"]
    assert [round(speed(core, 0.12, t=10.0 + 0.02 * k), 4) for k in range(4)] == [0.006, 0.012, 0.015, 0.015]
    assert core.swing_creep_summary("m1") == {"legs": 1, "ticks": 2, "given_back": 0}
    core2, _ = make(slew=True)
    speed(core2, 0.12, t=10.0)  # one halved tick the slew swallowed, then aligned
    for k in range(1, 100):
        speed(core2, 0.12, curvature=0.0, t=10.0 + 0.02 * k)
    assert core2.swing_creep_summary("m1") is None
    assert core2.swing_creep_release(12.02, "transport", core2.trackers["transport"]) is False
    assert core.swing_creep_release(10.1, "transport", trk) is True  # 2 of 4 moving ticks halved: given back


def test_the_ask_needs_half_the_window_halved():
    core, _ = make()
    trk = core.trackers["transport"]
    speed(core, 0.12, t=10.0)
    for k in range(1, 100):
        speed(core, 0.12, curvature=0.0, t=10.0 + 0.02 * k)  # aligned: the plain speed, not halved
    assert core.swing_creep_release(12.0, "transport", trk) is False


def test_a_cap_at_the_half_makes_no_difference_so_nothing_is_given_back():
    """Codex impl round 2 P1-2: a permission cap equal to the half sends the same speed with the option off -- the
    half changed nothing, it is not counted and the stall watch's ask is refused."""
    core, _ = make(slew=True)
    trk = core.trackers["transport"]
    for k in range(100):
        t = 10.0 + 0.02 * k
        core.obstacle["permission_cap"] = (t, 0.015)
        assert round(speed(core, 0.12, t=t), 4) == min(0.006 * (k + 1), 0.015)
    assert core.swing_creep_summary("m1") is None
    assert core.swing_creep_release(12.0, "transport", trk) is False


def test_the_no_motion_ask_is_named_in_the_warning():
    core, _ = make()
    trk = core.trackers["transport"]
    speed(core, 0.12, t=10.0)
    assert core.swing_creep_release(10.5, "transport", trk, "no_motion") is True
    speed(core, 0.12, t=10.52)
    assert [(w[1], w[2]["by"]) for w in core.hooks.warned] == [("swing_creep_stalled", "no_motion")]
    assert core.swing_creep_release(10.6, "transport", trk) is False  # once a leg


def test_the_last_five_centimetres_of_a_leg_are_not_halved():
    """Codex impl round 1 P2-2: inside the cusp watch's 5 cm (and the final end window) no stall asks the core, so the
    creep is left as it was there."""
    core, _ = make(leg_left=0.05)
    assert speed(core, 0.12) == pytest.approx(0.12 * CREEP_FACTOR)
    core, _ = make(leg_left=0.051)
    assert speed(core, 0.12) == pytest.approx(0.015)


def test_the_watchs_release_warns_on_the_next_tick_and_a_cancel_withdraws_it():
    """Codex impl round 1 P2-3: the release is the tick's pending decision -- withdrawn with its stall it leaves the
    leg halved and no warning; kept, its warning is written on the next tick."""
    core, _ = make()
    trk = core.trackers["transport"]
    speed(core, 0.12, t=10.0)
    assert core.swing_creep_release(10.0, "transport", trk) is True
    core.swing_creep_cancel()
    assert speed(core, 0.12, t=10.02) == pytest.approx(0.015) and core.hooks.warned == []
    assert core.swing_creep_release(10.02, "transport", trk) is True
    assert core.hooks.warned == []
    assert speed(core, 0.12, t=10.04) == pytest.approx(0.12 * CREEP_FACTOR)
    assert [(w[0], w[1]) for w in core.hooks.warned] == [(10.02, "swing_creep_stalled")]


def test_a_half_before_where_the_monitor_began_counting_does_not_count():
    """Codex impl round 3 P2-2: halved ticks before an obstacle's stand, then the plain speed after it -- the ask from
    the run that began after the stand is refused."""
    core, _ = make()
    trk = core.trackers["transport"]
    for k in range(50):
        speed(core, 0.12, t=10.0 + 0.02 * k)  # halved, up to 10.98
    for k in range(20):
        speed(core, 0.12, curvature=0.0, t=11.1 + 0.02 * k)  # aligned after the stand: not halved
    assert core.swing_creep_release(11.5, "transport", trk, "no_motion", 11.1) is False
    assert core.swing_creep_release(11.5, "transport", trk, "no_motion", None) is True
