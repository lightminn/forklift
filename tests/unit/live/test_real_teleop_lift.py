"""The real truck's R1/L1 lift state (hardware-day review item 6, teleop_lift.py): jog to the travel end, hold at the
measured height on release, the wheels at 0 until the hold settles, fresh presses only."""

import itertools
import re
from dataclasses import dataclass
from pathlib import Path

import pytest
import yaml

from forklift_core.live import teleop_lift as tl
from forklift_core.plant.real_vehicle import load_real_vehicle

REPO = Path(__file__).resolve().parents[3]


@dataclass
class St:
    boot_id: int = 1
    arm_gen: int = 1
    lift_m: float = 0.10
    duty_e4: tuple = (0, 0, 0, 0)
    last_rx_seq: int = 0
    mcu_time_us: int = 0


def ready(t_us=2_000_000, lift=0.10):
    """An armed jog object whose wheels have stood at 0 since t=0."""
    j = tl.TeleopLiftJog()
    j.arming((1, 1))
    j.observe(St(lift_m=lift, mcu_time_us=0))
    j.observe(St(lift_m=lift, mcu_time_us=t_us))
    return j


_MSG = itertools.count(1)


def press(j, d, *, permit=True, released=False, measured=0.10, msg=None):
    """One cycle on a new teleop message (``msg`` repeats an earlier one, as a cached message does)."""
    return j.step(permit=permit, lift_dir=d, released=released, measured=measured,
                  msg=(1, next(_MSG)) if msg is None else msg)


def test_the_board_range_is_the_boards():
    text = (REPO / "firmware/boards/weact_h743/src/board_config.c").read_text()
    lift = text[text.index("c.lift = (abs_axis_config)"):]
    lo = float(re.search(r"\.min_joint = (-?[0-9.]+)f", lift).group(1))
    hi = float(re.search(r"\.max_joint = (-?[0-9.]+)f", lift).group(1))
    assert (lo, hi) == (tl.BOARD_LIFT_MIN_M, tl.BOARD_LIFT_MAX_M)
    assert tl.BOARD_LIFT_MIN_M < tl.LIFT_JOG_LO_M < tl.LIFT_JOG_HI_M < tl.BOARD_LIFT_MAX_M


def test_a_fresh_press_jogs_to_the_end_with_the_wheels_at_zero():
    j = ready()
    assert press(j, 0, released=True).mode == "keep"  # nothing pressed, nothing jogged: the board keeps its target
    up = press(j, 1)
    assert (up.lift_m, up.mode, up.wheels_zero, up.jog) == (tl.LIFT_JOG_HI_M, "target", True, True)
    down = press(j, -1)
    assert down.lift_m == tl.LIFT_JOG_LO_M and down.ended  # a reversal ends the old direction's frames


def test_no_press_counts_before_a_release_is_reported():
    j = ready()
    assert not press(j, 1).jog  # held since the ARM: never reported released
    assert not press(j, 1, released=None).jog
    press(j, 0, released=True)
    assert press(j, 1).jog


def test_a_press_held_while_not_permitted_needs_a_new_press():
    j = ready()
    press(j, 0, released=True)
    assert not press(j, 1, permit=False).jog
    assert not press(j, 1).jog  # the permit came back, the same press does not start the lift
    press(j, 0, released=True)
    assert press(j, 1).jog


def test_the_release_holds_the_measured_height_and_keeps_the_wheels_until_settled():
    j = ready()
    press(j, 0, released=True)
    press(j, 1)
    rel = press(j, 0, released=True, measured=0.123)
    assert rel.ended and (rel.lift_m, rel.mode, rel.wheels_zero, rel.jog) == (0.123, "target", True, False)
    j.frame_queued(object(), 40, rel)
    # STATEs before the board took the hold frame do not settle it
    for t in range(0, 600_000, 20_000):
        j.observe(St(lift_m=0.123, last_rx_seq=39, mcu_time_us=3_000_000 + t))
    assert not j.settled
    t0 = 4_000_000
    j.observe(St(lift_m=0.123, duty_e4=(0, 0, 0, 500), last_rx_seq=40, mcu_time_us=t0))  # the H still driving
    j.observe(St(lift_m=0.123, last_rx_seq=40, mcu_time_us=t0 + 20_000))
    j.observe(St(lift_m=0.1235, last_rx_seq=40, mcu_time_us=t0 + 200_000))
    assert not j.settled and press(j, 0, released=True, measured=0.1235).wheels_zero
    j.observe(St(lift_m=0.1236, last_rx_seq=40, mcu_time_us=t0 + 320_000))
    assert j.settled
    after = press(j, 0, released=True, measured=0.1236)
    assert (after.lift_m, after.wheels_zero) == (0.123, False)  # the hold stays for the arming, the wheels go


def test_a_hold_that_never_settles_lets_the_wheels_go_with_a_warning():
    j = ready()
    press(j, 0, released=True)
    press(j, 1)
    rel = press(j, 0, released=True, measured=0.10)
    j.frame_queued(object(), 7, rel)
    for i in range(0, 110):
        j.observe(St(lift_m=0.10 + (0.003 if i % 2 else 0.0), last_rx_seq=7, mcu_time_us=3_000_000 + i * 20_000))
    assert j.settled and j.events and j.events[0]["kind"] == "lift_settle_timeout"


def test_no_measurement_at_release_keeps_the_boards_target():
    j = ready()
    press(j, 0, released=True)
    press(j, 1)
    rel = press(j, 0, permit=False, released=True, measured=None)
    assert rel.ended and rel.mode == "keep" and not rel.wheels_zero


def test_the_wheels_zero_time_restarts_after_a_nonzero_drive_the_board_took():
    j = ready()
    j.wheels_made(10)
    assert j.wheels_zero_s(St(mcu_time_us=3_000_000)) is None
    j.observe(St(last_rx_seq=9, mcu_time_us=3_000_000))  # before the board took it: not read
    assert j.zero_since is None
    j.observe(St(duty_e4=(300, 300, 0, 0), last_rx_seq=10, mcu_time_us=3_100_000))
    j.observe(St(last_rx_seq=10, mcu_time_us=3_200_000))
    assert j.wheels_zero_s(St(mcu_time_us=4_200_000)) == pytest.approx(1.0)


def test_a_new_arming_starts_over():
    j = ready()
    press(j, 0, released=True)
    press(j, 1)
    j.arming((1, 2))
    assert j.state == "keep" and j.need_release and j.zero_since is None
    j.observe(St(arm_gen=1, mcu_time_us=9_000_000))  # the old arming's STATE says nothing of this one
    assert j.zero_since is None


def test_the_view_shows_the_ends_and_the_directions_left():
    j = ready(lift=tl.LIFT_JOG_HI_M - 0.001)
    press(j, 0, released=True, measured=tl.LIFT_JOG_HI_M - 0.001)
    v = j.view(None)
    assert v["at_end"] == "high" and v["dirs"] == [-1]
    j.observe(St(lift_m=0.0005, mcu_time_us=3_000_000))
    assert j.view(None)["at_end"] == "low" and j.view(None)["dirs"] == [1]
    assert j.view("drive_input")["dirs"] == []


@pytest.mark.parametrize("measured,d", [(0.249, 1), (tl.LIFT_JOG_HI_M, 1), (-0.005, -1), (0.0, -1)])
def test_a_press_past_its_end_never_moves_the_fork_the_other_way(measured, d):
    """Codex impl r1 P1-1: at or past the jog end in the pressed direction nothing jogs (R1 at 249 mm would command
    245 mm, down); the other direction still goes."""
    j = ready(lift=measured)
    press(j, 0, released=True, measured=measured)
    assert not press(j, d, measured=measured).jog
    press(j, 0, released=True, measured=measured)  # the press that did not go needs a release (r2 P1-1)
    assert j.view(None)["dirs"] == [-d]
    assert press(j, -d, measured=measured).jog


def test_r1_and_l1_held_together_while_waiting_need_a_new_press():
    """Codex impl r1 P1-4: both lift buttons held (no direction, not released) while not permitted -- letting one go
    after the wait does not start the lift."""
    j = ready()
    press(j, 0, released=True)
    press(j, 0, permit=False, released=False)
    assert not press(j, 1, released=False).jog
    press(j, 0, released=True)
    assert press(j, 1).jog


def test_no_button_before_the_release_a_press_needs():
    j = ready()
    assert j.view(None)["dirs"] == []  # the ARM's need for a release
    press(j, 0, released=True)
    assert j.view(None)["dirs"] == [-1, 1]


def test_a_press_held_at_its_end_does_not_jog_again_when_the_fork_sags():
    """Codex impl r2 P1-1: R1 held at the upper end, the fork sagging back below it -- the same press does not jog."""
    top = tl.LIFT_JOG_HI_M - 0.002
    j = ready(lift=top)
    press(j, 0, released=True, measured=top)
    assert not press(j, 1, measured=top).jog
    assert not press(j, 1, measured=top - 0.004).jog
    press(j, 0, released=True, measured=top - 0.004)
    assert press(j, 1, measured=top - 0.004).jog


def test_r1_and_l1_held_together_while_permitted_need_a_new_press():
    """Codex impl r2 P1-1: both held while every other condition holds (they cancel to no direction), then L1 let go
    -- R1 alone does not start the lift."""
    j = ready()
    press(j, 0, released=True)
    press(j, 0, released=False)
    assert not press(j, 1, released=False).jog
    press(j, 0, released=True)
    assert press(j, 1).jog


def test_a_release_seen_before_the_lift_came_back_on_does_not_count():
    """Codex impl r2 P1-2: the cached neutral message from before the part came back on is not the release a new
    press needs; a message received after it is."""
    j = ready()
    press(j, 0, released=True, msg=(1, 10_000))
    j.part_back_on()
    assert press(j, 0, released=True, msg=(1, 10_000)).mode == "keep" and j.need_release
    assert not press(j, 1, msg=(1, 10_000)).jog
    press(j, 0, released=True, msg=(1, 10_001))
    assert not j.need_release and press(j, 1, msg=(1, 10_002)).jog


def test_a_release_queued_before_the_lift_came_back_on_does_not_count():
    """Codex impl r3: a neutral put in the link before the ON request, handled in the cycle after it, is not the
    release -- the identity of what was waiting at ON is the boundary."""
    j = ready()
    press(j, 0, released=True, msg=(1, 20_000))
    j.part_back_on(pending=(1, 20_001))
    press(j, 0, released=True, msg=(1, 20_001))
    assert j.need_release and not press(j, 1, msg=(1, 20_001)).jog
    press(j, 0, released=True, msg=(1, 20_002))
    assert not j.need_release


def test_a_release_seen_before_the_arming_does_not_count():
    j = tl.TeleopLiftJog()
    j.step(permit=False, lift_dir=0, released=True, measured=0.10, msg=(1, 7))
    j.arming((1, 1))
    j.observe(St(mcu_time_us=0))
    j.observe(St(mcu_time_us=2_000_000))
    press(j, 0, released=True, msg=(1, 7))
    assert j.need_release
    press(j, 0, released=True, msg=(2, 0))  # the arbiter's seqs start again with the new arming
    assert not j.need_release


def test_no_message_identity_never_counts_as_a_release():
    j = ready()
    j.step(permit=True, lift_dir=0, released=True, measured=0.10, msg=None)
    assert j.need_release


def _lift_cfg(measured: bool, travel=(-0.01, 0.25)):
    from forklift_core.plant.real_lift import lift_from_mapping

    sec = yaml.safe_load((REPO / "config/real/vehicle.yaml").read_text())["lift"]
    for k in ("turns_per_m", "count_sign", "duty_sign", "travel_m"):
        sec[k]["provenance"] = {"source": "test", "measured": measured, "until": "none" if measured else "S3"}
    sec["travel_m"]["value"] = list(travel)
    return lift_from_mapping(sec)


def test_the_jog_ends_follow_the_board_the_vehicle_yaml_builds():
    # lift L2a-1 (plan 2.8): today's yaml (the four items unmeasured) builds bc0f97f8's single-turn board
    today = load_real_vehicle(REPO / "config/real/vehicle.yaml").lift
    assert tl.teleop_lift_ends(today) == (tl.LIFT_JOG_LO_M, tl.LIFT_JOG_HI_M)
    assert tl.teleop_lift_ends(_lift_cfg(False, (-0.01, 0.40))) == (tl.LIFT_JOG_LO_M, tl.LIFT_JOG_HI_M)
    # measured: the multi-turn board clips its target to travel_m, so the ends sit the margin inside it
    lo, hi = tl.teleop_lift_ends(_lift_cfg(True, (-0.01, 0.40)))
    assert (lo, hi) == (0.0, pytest.approx(0.40 - tl.LIFT_END_MARGIN_M))
    lo, hi = tl.teleop_lift_ends(_lift_cfg(True, (-0.002, 0.30)))
    assert (lo, hi) == (pytest.approx(-0.002 + tl.LIFT_END_MARGIN_M), pytest.approx(0.30 - tl.LIFT_END_MARGIN_M))
    # 0 m (the power-on origin, the floor) has to be inside a multi-turn range (Codex L2a impl r4 P2-1); a
    # single-turn lift is not bound by it
    for bad in ((0.02, 0.30), (-0.30, -0.01), (-0.30, 0.0)):
        with pytest.raises(ValueError, match="hold 0 m"):
            _lift_cfg(True, bad)
    _lift_cfg(False, (0.02, 0.30))
    with pytest.raises(ValueError):
        tl.teleop_lift_ends(_lift_cfg(True, (0.0, 0.008)))
    j = tl.TeleopLiftJog(*tl.teleop_lift_ends(_lift_cfg(True, (-0.01, 0.40))))
    assert j.hi == pytest.approx(0.395)


def test_the_lowering_needs_a_multiturn_config_and_a_multiturn_board():
    from types import SimpleNamespace

    from forklift_core.live.real_preconditions import _short_calibration
    from forklift_core.live.teleop_lift import multiturn_board, teleop_lift_lower_calibration

    calib = "b5ae16fc" + "0" * 56
    on = SimpleNamespace(lift=_lift_cfg(True), calibration_id=calib)
    off = SimpleNamespace(lift=_lift_cfg(False), calibration_id=calib)
    assert teleop_lift_lower_calibration(on) == _short_calibration(calib) == 0xB5AE16FC
    assert teleop_lift_lower_calibration(off) is None
    assert multiturn_board("forklift-mcu normal OPEN abc rec=1f4207f4 lift=mt")
    assert multiturn_board("forklift-mcu commission OPEN abc rec=1f4207f4 lift=mt lim=lr1 sa1")
    assert not multiturn_board("forklift-mcu normal OPEN abc rec=1f4207f4") and not multiturn_board(None)
