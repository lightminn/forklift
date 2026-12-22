"""The core's command assembly with the real truck's fixed play compensation
(docs/plans/2026-12-12-real-play-compensation.md D2a, D4, partial use per segment)."""

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.mission.core import MissionCore
from forklift_core.mission.state import MissionState
from forklift_core.plant import steer_link
from forklift_core.plant.kinematics import RealKinematics
from forklift_core.plant.link_play import LinkPlay
from forklift_core.plant.real_play import RealPlayModel, play_for_vehicle
from forklift_core.plant.real_vehicle import load_real_vehicle

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plant"))
from test_real_play import entry  # noqa: E402

UP, DOWN = 0.040, 0.030


def make(*, phase="transport", steering=0.0, loaded=False, pocket_check=False, conditions=None, known=True):
    # the operating vehicle file: its +-45 deg map leaves room past the AUTO cap (the old test map does not: refused)
    kin = RealKinematics(load_real_vehicle(Path(__file__).resolve().parents[3] / "config/real/vehicle.yaml"))
    over = {} if conditions is None else {"conditions": conditions}
    kin.play = RealPlayModel(play_for_vehicle(entry(**over), kin.cfg))
    warns = []
    meas = {"q": steering}
    hooks = SimpleNamespace(steering_position=lambda: np.array([meas["q"]]), loaded=lambda: loaded,
                            play_standing=lambda: meas.get("standing", True),
                            warn=lambda t, kind, values: warns.append((kind, values)))
    tracker = SimpleNamespace(_book={"serial": 1}, remaining_to_goal_m=lambda: 0.1, progress_m=lambda: 5.0)
    options = SimpleNamespace(command_accel_mps2=0.8, obstacle_act=False, kinematics=kin, pocket_check=pocket_check)
    core = MissionCore(MissionState(phase=phase, phase_started=0.0), state={"transitions": []}, obstacle={},
                       slam=None, pocket={"check": None}, paths={}, trackers={phase: tracker},
                       geometry=SimpleNamespace(alignment_straight_m=0.5, delivery_straight_m=0.5),
                       settings={}, pallet_geometry=None, hooks=hooks, near=None, options=options)
    core.exit_prefix_m = lambda: 0.0
    core.scene_replan_allowed = lambda: False
    core.commands = SimpleNamespace(adopted_id="m1", mission_id="m1", status="running", queue=lambda *_: None)
    core.warns = warns
    core.meas = meas
    if known:
        press(core)
    return core, kin


def press(core):
    """Standing presteer stand-in: the measured motor turns one full play upper bound up (the contact side known)."""
    play = core.kinematics.play
    play.segment(direction=1, loaded=False)
    q = core.meas["q"]
    while q < core.meas["q"] + play.comp.full_play_upper_rad + 0.005:
        q += 0.005
        play.measured(q)
    core.meas["q"] = q
    core.meas["w"] = q - UP


def assemble(core, *, speed=0.3, curvature=0.3, kappa=0.3, holds=(False,) * 5, dt=1.0):
    core.real_play_gate(10.0, speed)  # the real loop asks it before the permission
    steer = np.array([core.meas["q"]])
    out = core.assemble_command(10.0, dt, speed, curvature, kappa, steer, *holds)
    return out, steer


def test_known_contact_drives_the_motor_past_the_target_by_the_half():
    core, kin = make()
    q_target = kin.cfg.steering.angle(0.3)
    out, steer = assemble(core)  # dt 1 s: the slew reaches the target
    assert steer[0] == pytest.approx(q_target + UP)
    assert out.drive.curvature_inv_m == pytest.approx(kin.cfg.steering.curvature(q_target))  # the wheel side's


def test_the_cap_angle_goes_past_by_the_half():
    core, kin = make()
    cap = kin.cfg.auto_command_curvature_range[1]
    _, steer = assemble(core, curvature=cap)
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(cap) + UP)


def test_unknown_contact_gets_no_inverse_but_the_standing_presteer():
    """PR-1a gave the bare target here; PR-2a's presteer replaces it (D2b): no inverse, wheels at zero, the motor
    turned one full play toward the centre."""
    core, kin = make(known=False)
    kin.play.measured(0.0)
    out, steer = assemble(core)
    assert out.drive.speed_mps == 0.0
    assert steer[0] == pytest.approx(kin.play.comp.full_play_upper_rad + 0.020)  # from 0: toward +
    assert steer[0] != pytest.approx(kin.cfg.steering.angle(0.3) + UP)


def test_a_hold_keeps_the_steering_and_no_inverse():
    core, kin = make()
    q0 = core.meas["q"]
    _, steer = assemble(core, holds=(False, True, False, False, False))
    assert steer[0] == pytest.approx(q0)


def test_outside_path_following_no_inverse():
    core, kin = make(phase="insert")
    _, steer = assemble(core)
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(0.3))


def test_pocket_check_active_on_the_docking_straight_no_inverse():
    core, kin = make(phase="approach", pocket_check=True)  # remaining 0.1 m <= the 0.5 m straight
    _, steer = assemble(core)
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(0.3))


def follows(core):
    core.docking_follows_slam = lambda: True  # the rule itself: test_real_loop_insert_follow.py
    return core


@pytest.mark.parametrize("phase", ["approach", "insert"])
def test_a_docking_that_follows_the_slam_keeps_the_inverse(phase):
    """docs/plans/2026-12-17-insert-follow-slam.md: steered to the end through the bare play, an exact entry left 24 mm."""
    core, kin = make(phase=phase, pocket_check=True)
    _, steer = assemble(follows(core))
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(0.3) + UP)


@pytest.mark.parametrize("phase", ["lift", "extract", "lower", "withdraw"])
def test_the_other_pocket_phases_stay_without_it(phase):
    core, kin = make(phase=phase, pocket_check=True)
    _, steer = assemble(follows(core))
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(0.3))


def test_the_near_tracker_still_steers_without_it():
    core, kin = make(phase="insert", pocket_check=True)
    core.near = {"tracker": object(), "commands": SimpleNamespace(add=lambda *_: None)}
    _, steer = assemble(follows(core))
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(0.3))


def test_the_side_is_found_standing_on_the_docking_straight():
    core, kin = make(phase="approach", pocket_check=True, known=False)
    kin.play.measured(0.0)
    out, steer = assemble(follows(core))
    assert out.drive.speed_mps == 0.0 and steer[0] == pytest.approx(kin.play.comp.full_play_upper_rad + 0.020)


def test_a_side_lost_in_the_pocket_is_warned_and_driven_on_without_it():
    """Lead 2026-12-17: neither a standing search turn between the pocket's walls nor a hand-over."""
    core, kin = make(phase="insert", pocket_check=True, known=False)
    kin.play.measured(0.0)
    follows(core)
    for _ in range(2):
        core.meas["q"] = 0.0
        out, steer = assemble(core)
        assert out.drive.speed_mps > 0.0 and steer[0] == pytest.approx(kin.cfg.steering.angle(0.3))
    assert [k for k, _ in core.warns].count("play_side_unknown") == 1


def test_no_standing_turn_in_the_pocket_for_a_wheel_outside_the_auto_range():
    core, kin = make(phase="insert", pocket_check=True)
    kin.play.outside_auto = lambda _q: True
    out, steer = assemble(follows(core))
    assert out.drive.speed_mps > 0.0 and steer[0] == pytest.approx(kin.cfg.steering.angle(0.3) + UP)


def test_approach_off_the_straight_keeps_the_inverse():
    core, kin = make(phase="approach", pocket_check=True)
    core.trackers["approach"].remaining_to_goal_m = lambda: 3.0
    _, steer = assemble(core)
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(0.3) + UP)


def test_an_unlisted_condition_at_a_standing_start_turns_it_off_with_one_warning():
    core, kin = make(loaded=True, conditions=["unloaded_forward"])
    _, steer = assemble(core)
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(0.3))
    assert not kin.play.active
    assemble(core)
    assert [w[0] for w in core.warns] == ["play_compensation_off"]
    assert core.warns[0][1]["condition"] == "loaded_forward"


def test_the_gate_does_not_change_while_moving():
    core, kin = make(loaded=False, conditions=["unloaded_forward"])
    core.meas["standing"] = False  # moving (or a motion frame outstanding)
    core.hooks.loaded = lambda: True
    _, steer = assemble(core)
    assert kin.play.active  # still the segment's
    assert steer[0] == pytest.approx(kin.cfg.steering.angle(0.3) + UP)


def test_a_non_finite_reading_gets_no_inverse():
    core, kin = make()
    q = core.meas["q"]
    core.hooks.steering_position = lambda: np.array([float("nan")])
    steer = np.array([q])
    core.assemble_command(10.0, 1.0, 0.3, 0.3, 0.3, steer, *(False,) * 5)  # the core's refusal stops it
    assert steer[0] == pytest.approx(q)  # held: no inverse on an unknown reading


def test_a_new_direction_waits_for_the_confirmed_standstill():
    core, kin = make(conditions=["unloaded_forward", "unloaded_reverse"])
    assert kin.play.condition == "unloaded_forward"
    core.meas["standing"] = False
    assert core.real_play_gate(10.0, -0.2) is True  # reverse asked, not confirmed standing: hold
    assert core.real_play_gate(10.0, 0.2) is False  # the segment it holds: go on
    core.meas["standing"] = True
    assert core.real_play_gate(10.0, -0.2) is False and kin.play.condition == "unloaded_reverse"


def test_no_standing_hook_never_moves_the_gate():
    core, kin = make(loaded=True, conditions=["unloaded_forward"])
    del core.hooks.play_standing
    assemble(core)
    assert kin.play.active  # still the presteer's segment: nothing confirmed a standstill


def test_an_unknown_contact_presteers_standing_until_it_is_known():
    """D2b (Codex plan review 2-5 P1): on with the contact side unknown the wheels stay at zero and the motor turns
    one full play upper bound one way; once the side is known the inverse drives as usual."""
    core, kin = make(steering=0.10, known=False)
    play = kin.play
    core.real_play_gate(10.0, 0.3)
    assert play.active and not play.contact_known
    play.measured(core.meas["q"])
    need = play.comp.full_play_upper_rad + 0.020
    out, steer = assemble(core, dt=0.02)
    assert out.drive.speed_mps == 0.0
    target = 0.10 - need  # toward the centre
    for _ in range(400):
        if play.contact_known:
            break
        core.meas["q"] = float(steer[0])
        play.measured(core.meas["q"])  # the STATE path feeds the model
        out, steer = assemble(core, dt=0.02)
        assert out.drive.speed_mps == 0.0 or play.contact_known
        assert float(steer[0]) >= target - 1e-9
    assert play.contact_known
    out, steer = assemble(core, dt=1.0)
    assert out.drive.speed_mps != 0.0


def test_no_presteer_on_a_hold_or_outside_path_following():
    core, kin = make(steering=0.10, known=False)
    core.real_play_gate(10.0, 0.3)
    kin.play.measured(0.10)
    _, steer = assemble(core, holds=(False, False, True, False, False))  # a dwell hold: steering held
    assert steer[0] == pytest.approx(0.10)


def test_the_presteer_is_recorded_once_per_start():
    core, kin = make(steering=0.10, known=False)
    core.real_play_gate(10.0, 0.3)
    kin.play.measured(0.10)
    for _ in range(3):
        assemble(core, dt=0.02)
    assert [k for k, _ in core.warns].count("play_presteer") == 1
    kin.play.lost()
    kin.play.measured(0.10)
    assemble(core, dt=0.02)
    assert [k for k, _ in core.warns].count("play_presteer") == 2


def test_no_drive_while_the_wheel_is_outside_the_auto_range():
    """Codex PR-2a r1 P1: from KTH 0.450 the presteer leaves the wheel near 0.40, past the AUTO cap; the wheels stay at
    zero while the inverse turns them in, and drive once inside."""
    core, kin = make(steering=0.45, known=False)
    play = kin.play
    core.real_play_gate(10.0, 0.3)
    play.measured(0.45)
    seen_outside = False
    for _ in range(600):
        out, steer = assemble(core, dt=0.02)
        if play.contact_known and play.outside_auto(core.meas["q"]):
            seen_outside = True
        if play.contact_known and not play.outside_auto(core.meas["q"]) and out.drive.speed_mps != 0.0:
            break
        if out.drive.speed_mps != 0.0:
            raise AssertionError("drove before settling")
        core.meas["q"] = float(steer[0])
        play.measured(core.meas["q"])
    assert seen_outside and out.drive.speed_mps != 0.0
    assert play.wheel(core.meas["q"]) <= play.comp.auto_angle_range[1]


def _settle_from(core, play, q0, short=0.0):
    """Presteer and settle from q0 with the motor stopping ``short`` before each target (the truck's 8-12 mrad)."""
    core.real_play_gate(10.0, 0.3)
    play.measured(q0)
    for _ in range(800):
        out, steer = assemble(core, curvature=core.kinematics.cfg.auto_command_curvature_range[1], dt=0.02)
        if out.drive.speed_mps != 0.0:
            assert play.wheel(core.meas["q"]) <= play.comp.auto_angle_range[1] + 1e-12  # never past the cap (r2 P1)
            return out
        q, tgt = core.meas["q"], float(steer[0])
        step = tgt - q
        core.meas["q"] = q + step - (short if abs(step) > short and step > 0 else -short if abs(step) > short else step)
        play.measured(core.meas["q"])
    raise AssertionError("never drove")


def test_settling_in_completes_with_a_10_mrad_stop_short_and_never_drives_past_the_cap():
    core, kin = make(steering=0.45, known=False)
    _settle_from(core, kin.play, 0.45, short=0.010)


def test_after_settling_a_counts_excursion_on_the_cap_does_not_stop_the_truck():
    core, kin = make(steering=0.45, known=False)
    play = kin.play
    _settle_from(core, play, 0.45)
    hi = play.comp.auto_angle_range[1]
    q = hi + play.comp.half_up_rad + 0.003  # the motor 3 mrad past its inverse target: the wheel 3 mrad past the cap
    play.measured(q)
    core.meas["q"] = q
    assert play.wheel(q) > hi and not play.outside_auto(q)
    out, _ = assemble(core, curvature=kin.cfg.auto_command_curvature_range[1], dt=0.02)
    assert out.drive.speed_mps != 0.0


def test_past_the_band_after_settling_the_truck_settles_in_again():
    """Codex PR-2a r3 P1: a wheel at 0.300 after settling (past the cap 0.2326 by more than the band) stops the wheels
    and settles in again."""
    core, kin = make(steering=0.45, known=False)
    play = kin.play
    _settle_from(core, play, 0.45)
    q = 0.300 + play.comp.half_up_rad
    play.measured(q)
    core.meas["q"] = q
    assert play.wheel(q) == pytest.approx(0.300) and play.outside_auto(q)
    out, _ = assemble(core, curvature=kin.cfg.auto_command_curvature_range[1], dt=0.02)
    assert out.drive.speed_mps == 0.0


def test_the_backoff_standing_steer_presteers_an_unknown_contact():
    """docs/plans/2026-12-11-real-blocked-escape.md section 8 (Codex r5 P2): the standing steer's request is zero, yet
    with the contact side unknown its motor target is the presteer (one full play one way), not the prefix's angle --
    a turn to the prefix shorter than the play would never learn the side. Without the stage a zero request keeps the
    bare target."""
    core, kin = make(steering=-0.04, known=False)
    play = kin.play
    play.segment(direction=1, loaded=False)
    play.measured(-0.04)
    need = play.comp.full_play_upper_rad + 0.020
    core.standing_steer_t = 10.0
    out, steer = assemble(core, speed=0.0, curvature=0.0, kappa=0.0)
    assert out.drive.speed_mps == 0.0
    assert abs(float(steer[0]) + 0.04) == pytest.approx(need)
    core2, kin2 = make(steering=-0.04, known=False)
    kin2.play.segment(direction=1, loaded=False)
    kin2.play.measured(-0.04)
    _, steer2 = assemble(core2, speed=0.0, curvature=0.0, kappa=0.0)
    assert float(steer2[0]) == pytest.approx(kin2.cfg.steering.angle(0.0))


# --- the measured table in its place (docs/plans/2026-12-22-operating-link-play.md 1) -----------------------------------
def make_table(q=0.0, **kw):
    core, kin = make(known=False, steering=q, **kw)
    kin.play = LinkPlay(steer_link.load(use="loose"), kin.cfg.steering)
    kin.play.measured(q)
    return core, kin


@pytest.mark.parametrize("phase", ["transport", "approach", "insert", "extract", "withdraw"])
def test_the_table_steers_every_phase_at_once(phase):
    core, kin = make_table(phase=phase, pocket_check=True)
    out, steer = assemble(core)
    assert kin.cfg.steering.curvature(kin.play.command_wheel(steer[0])) == pytest.approx(0.3, abs=0.01)
    assert steer[0] > kin.cfg.steering.angle(0.3) + 0.1  # well past the bare angle
    assert core.warns == []


def test_the_table_never_waits_at_the_gate():
    core, _ = make_table()
    core.meas["standing"] = False
    assert core.real_play_gate(10.0, 0.2) is False and core.real_play_gate(10.0, -0.2) is False


@pytest.mark.parametrize("q", [0.1, 0.623])  # +35.7 deg too: past the new targets' 30 deg
def test_a_hold_keeps_the_steering_through_the_table(q):
    core, _ = make_table(q=q)
    _, steer = assemble(core, holds=(False, True, False, False, False))
    assert steer[0] == pytest.approx(q)  # the command as it was


def test_a_scene_replan_steers_without_the_table():
    core, kin = make_table()
    core.scene_replan = SimpleNamespace(active=lambda: True)
    assert core._real_play_applies() is False  # noqa: SLF001
