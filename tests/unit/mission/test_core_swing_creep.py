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


def make(*, phase="transport", steering=0.0, on=True):
    kin = RealKinematics(load_real_vehicle(VEHICLE))
    hooks = SimpleNamespace(steering_position=lambda: np.array([steering]), loaded=lambda: False,
                            warn=lambda *a: None)
    tracker = SimpleNamespace(_book={"serial": 1}, remaining_to_goal_m=lambda: 1.0, progress_m=lambda: 1.0)
    options = SimpleNamespace(command_accel_mps2=0.8, obstacle_act=False, kinematics=kin,
                              **({"real_swing_creep": True} if on else {}))
    core = MissionCore(MissionState(phase=phase, phase_started=0.0), state={"transitions": []}, obstacle={},
                       slam=None, pocket={"check": None}, paths={}, trackers={phase: tracker},
                       geometry=SimpleNamespace(alignment_straight_m=0.5, delivery_straight_m=0.5),
                       settings={}, pallet_geometry=None, hooks=hooks, near=None, options=options)
    core.exit_prefix_m = lambda: 0.0
    core.scene_replan_allowed = lambda: False
    core.commands = SimpleNamespace(adopted_id="m1", mission_id="m1", status="running", queue=lambda *_: None)
    return core, kin


def speed(core, requested, curvature=-0.3):
    """The assembled wheel speed for a request steering far from where the steering stands (0 rad)."""
    out = core.assemble_command(10.0, 0.02, requested, curvature, 0.0, np.array([0.0]), *(False,) * 5)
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
