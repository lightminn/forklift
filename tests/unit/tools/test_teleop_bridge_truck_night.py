"""The 2026-12-08 truck-night values as the real teleop bridge uses them (user on the floor): the steering map to the
mechanism ends with the curvature cap following it, creep off, 0.5 m/s, the command age 1.0 s on the truck only, and a
DEGRADE session's judged obstacle shown rather than obeyed."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

from test_teleop_bridge_survey import NoDevice

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import teleop_bridge as tb  # noqa: E402

from forklift_core.live import real_teleop as rt  # noqa: E402
from forklift_core.live import stop_why  # noqa: E402
from forklift_core.plant.kinematics import RealKinematics, teleop_limit_overrides  # noqa: E402
from forklift_core.plant.real_vehicle import load_real_vehicle  # noqa: E402
from forklift_core.safety.arbiter import ArbiterConfig  # noqa: E402

VEH = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")


def test_the_steering_map_reaches_45_degrees_and_the_teleop_cap_follows_it():
    lo, hi = VEH.steering.curvature_range
    assert hi == pytest.approx(1.51515) and lo == pytest.approx(-1.51515)  # tan(45 deg) / 0.66
    lim = teleop_limit_overrides(RealKinematics(VEH))
    assert lim["curvature_inv_m"] == pytest.approx(1.51515)
    assert lim["creep_threshold_rad"] == 10.0  # creep off: never below the steering error a turn can make


def test_auto_keeps_its_creep_and_its_curvature_cap():
    """Codex P2: the teleop's settings must not reach AUTO -- its creep stays 0.05 and its planner / tracker cap stays
    the pre-night command range (0.3616 1/m), far from the mechanism ends the firmware no longer latches at."""
    from forklift_core.live.real_run import planning_settings
    k = RealKinematics(VEH)
    assert k.creep_threshold_rad == 0.05 and k.teleop_creep_threshold_rad == 10.0
    assert teleop_limit_overrides(k)["curvature_rate_inv_m_s"] == 2.0  # 0.5 held the steering slow (truck 2026-12-23)
    assert VEH.auto_command_curvature_range == pytest.approx((-0.3616, 0.3616))
    settings, _planner, cap = planning_settings({"lift_target_m": 0.1, "lift_rate_mps": 0.05,
                                                 "drive_acceleration_mps2": 0.5, "withdraw_speed_mps": 0.1}, k)
    assert cap == pytest.approx(0.3616) and settings["tracker_curvature_inv_m"] == pytest.approx(0.3616)
    q = k.steering_targets(cap)
    assert q is not None and abs(q[0]) < 0.4769  # inside the measured ends less 3 deg


def test_the_teleop_speed_cap_is_half_a_metre_a_second():
    assert VEH.teleop_speed_limit_mps == 0.5


def test_the_command_age_is_one_second_on_the_truck_only():
    b = tb.Bridge(NoDevice(), safety_watch=False)
    assert b.arbiter.config.command_max_age_s == tb.COMMAND_MAX_AGE_S == 1.0
    assert ArbiterConfig().command_max_age_s == 0.30  # the simulated consoles keep design 5.4's figure


def test_a_degrade_bridge_shows_obstacles_by_default_and_the_switch_turns_the_stop_back_on():
    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=True)
    assert b.core.obstacle_advisory
    assert any("사람 판단" in n for n in b.degrade_notes())
    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=True, obstacle_advisory=False)
    assert not b.core.obstacle_advisory and not any("사람 판단" in n for n in b.degrade_notes())
    assert not tb.Bridge(NoDevice(), safety_watch=False).core.obstacle_advisory  # outside DEGRADE: never


def test_a_hand_driven_survey_only_shows_obstacles():
    assert tb.Bridge(NoDevice(), safety_watch=False, survey_advisory=True).core.survey_advisory
    assert not tb.Bridge(NoDevice(), safety_watch=False, survey_advisory=True, degrade=True).core.survey_advisory
    src = (REPO / "tools/teleop_bridge.py").read_text(encoding="utf-8")
    assert "by_hand = surveying and not (args.profile or args.obstacle_stop)" in src
    assert "survey_advisory=by_hand" in src and "by_hand=by_hand)" in src


def test_the_top_line_names_an_advisory_obstacle_only_while_armed():
    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=True)
    b.core._last_cycle_ns = 5  # noqa: SLF001
    b.core._advisories[1] = (5, "occupied")  # noqa: SLF001
    assert b._advisory() is None  # noqa: SLF001 -- not armed
    b.core.phase = rt.READY
    assert b._advisory() == "occupied"  # noqa: SLF001
    b.core._last_cycle_ns = 6  # noqa: SLF001 -- a later cycle without it
    assert b._advisory() is None  # noqa: SLF001
    w = stop_why.why_view(mcu_mode=None, fault_flags=0, mode="TELEOP", stop=None, arm_wait=None, advisory="blocked")
    assert w["text"].startswith("장애물 있음(사람 판단)") and w["tone"] == "wait" and not w["clear"]
    assert not any(stop_why.stop_text(r).isascii() for r in rt.OBSTACLE_REASONS)  # no code of the program's in what a person reads
    # a stop or a fault comes first
    w = stop_why.why_view(mcu_mode=None, fault_flags=0, mode="STOPPED", stop=("stop:console", 0), arm_wait=None,
                          advisory="blocked")
    assert w["text"].startswith("정지:")


def test_the_cli_switch_exists():
    src = (REPO / "tools" / "teleop_bridge.py").read_text()
    assert '"--obstacle-stop"' in src and "obstacle_advisory=not args.obstacle_stop" in src
