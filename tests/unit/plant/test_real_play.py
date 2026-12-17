"""The real truck's fixed steering play compensation (docs/plans/2026-12-12-real-play-compensation.md D1-D3)."""

import copy
import math

import pytest

from forklift_core.plant.real_play import CONDITIONS, RealPlayModel, parse_play_compensation

ANGLES = (-0.7854, 0.7854)
AUTO = (-0.2326, 0.2326)
MARGIN = 0.0031


def entry(**over):
    e = {
        "mode": "fixed",
        "half_up_rad": 0.040,
        "half_down_rad": 0.030,
        "full_play_upper_rad": 0.080,
        "mechanism_end_rad": 0.529,
        "conditions": ["unloaded_forward", "unloaded_reverse"],
        "evidence": {"record": "data/jetson_check/2026-12-20/steer_yaw-play", "e_up_rad": 0.010, "e_down_rad": 0.012,
                     "cross_check": {"complete": True, "crossed": True, "at_cap": False, "uncrossed_m": 0.0,
                                     "mismatch_m": 0.0},
                     "lead_agreement": "lead 2026-12-20"},
        "provenance": {"source": "hwday_2026_12_20_row4_row4a", "measured": True, "until": "remeasured"},
    }
    e.update(over)
    return e


def parse(e):
    return parse_play_compensation(e, angle_range=ANGLES, auto_angle_range=AUTO, command_margin_rad=MARGIN)


def test_absent_is_none():
    assert parse(None) is None


def test_parses_a_complete_entry():
    c = parse(entry())
    assert (c.half_up_rad, c.half_down_rad) == (0.040, 0.030)
    assert c.conditions == frozenset({"unloaded_forward", "unloaded_reverse"})
    assert c.ceiling_rad == pytest.approx((AUTO[0] - 0.030, AUTO[1] + 0.040))
    assert set(CONDITIONS) == {"unloaded_forward", "unloaded_reverse", "loaded_forward", "loaded_reverse"}


@pytest.mark.parametrize("bad", [
    {"mode": "learn"},
    {"half_up_rad": -0.001},
    {"half_down_rad": 0.0586},  # above STEERING_BACKLASH_RAD / 2: the stop bounds assume it
    {"half_up_rad": float("nan")},
    {"full_play_upper_rad": 0.069},  # below the two halves
    {"full_play_upper_rad": 0.118},  # above the backlash the bounds assume
    {"half_up_rad": 0.002, "half_down_rad": 0.002, "full_play_upper_rad": 0.004},  # under two side bands
    {"conditions": []},
    {"conditions": ["loaded_sideways"]},
    {"provenance": {"source": "x", "measured": False, "until": "y"}},  # not measured, yet with a cross check
    {"provenance": {"source": "x", "measured": None, "until": "y"}},
    {"mechanism_end_rad": 0.27},  # q_auto + h_up above the mechanism end minus the margin
])
def test_refuses_a_bad_entry(bad):
    with pytest.raises(ValueError):
        parse(entry(**bad))


@pytest.mark.parametrize("path", [("record",), ("e_up_rad",), ("e_down_rad",), ("lead_agreement",),
                                  ("cross_check", "complete", False), ("cross_check", "crossed", False),
                                  ("cross_check", "at_cap", True), ("cross_check", "uncrossed_m", 0.3),
                                  ("cross_check", "mismatch_m", 0.1)])
def test_refuses_missing_or_failed_evidence(path):
    e = entry()
    ev = copy.deepcopy(e["evidence"])
    if len(path) == 1:
        del ev[path[0]]
    else:
        ev[path[0]][path[1]] = path[2]
    e["evidence"] = ev
    with pytest.raises(ValueError):
        parse(e)


def test_refuses_an_unknown_key():
    with pytest.raises(ValueError):
        parse(entry(extra=1))


def model(**over):
    m = RealPlayModel(parse(entry(**over)))
    m.segment(direction=1, loaded=False)
    return m


def press_known(m, start=0.0, side=1):
    """Turn the motor one full play upper bound one way on continuous readings: the contact side is then known."""
    step = 0.005 * side
    q = start
    m.measured(q)
    while abs(q - start) < m.comp.full_play_upper_rad + 1e-9:
        q += step
        m.measured(q)
    return q


def test_contact_unknown_at_start_commands_the_target_unchanged():
    m = model()
    m.measured(0.0)
    assert not m.contact_known
    assert m.motor_target(0.2, 0.0) == pytest.approx(0.2)
    assert m.wheel_range(0.0) == pytest.approx((-0.040, 0.030))  # pushed up, the wheel trails h_up below


def test_one_full_play_one_way_fixes_the_contact_side():
    m = model()
    q = press_known(m, side=1)
    assert m.contact_known
    assert m.wheel(q) == pytest.approx(q - 0.040)


def test_a_reversal_inside_the_presteer_restarts_it():
    m = model()
    m.measured(0.0)
    m.measured(0.05)
    m.measured(0.04)  # back down before a full play
    m.measured(0.0)
    assert not m.contact_known


def test_known_contact_inverse_by_side():
    m = model()
    q = press_known(m, side=1)
    w = m.wheel(q)
    assert m.motor_target(w + 0.1, q) == pytest.approx(w + 0.1 + 0.040)  # pushing up adds h_up
    assert m.motor_target(w - 0.1, q) == pytest.approx(w - 0.1 - 0.030)  # pushing down subtracts h_down


def test_inverse_clipped_at_the_per_side_ceiling():
    m = model()
    q = press_known(m, side=1)
    assert m.motor_target(AUTO[1], q) == pytest.approx(AUTO[1] + 0.040)
    assert m.motor_target(0.5, q) == pytest.approx(AUTO[1] + 0.040)
    assert m.motor_target(-0.5, q) == pytest.approx(AUTO[0] - 0.030)


def test_wheel_holds_through_a_reversal_until_the_play_is_crossed():
    m = model()
    q = press_known(m, side=1)
    w = m.wheel(q)
    m.measured(q - 0.05)  # down by less than the full play (0.070)
    assert m.wheel(q - 0.05) == pytest.approx(w)
    m.measured(q - 0.10)
    assert m.wheel(q - 0.10) == pytest.approx(q - 0.10 + 0.030)


def test_a_lost_reading_makes_the_contact_unknown():
    m = model()
    q = press_known(m, side=1)
    m.lost()
    assert not m.contact_known
    assert m.motor_target(0.1, q) == pytest.approx(0.1)


def test_command_wheel_carries_the_measured_wheel_to_the_command():
    m = model()
    q = press_known(m, side=1)  # wheel at q - 0.040
    w = q - 0.040
    assert m.command_wheel(q + 0.02) == pytest.approx(w + 0.02)  # pushed further up
    assert m.command_wheel(q - 0.03) == pytest.approx(w)  # inside the play: the wheel stays
    assert m.command_wheel(q - 0.10) == pytest.approx(q - 0.10 + 0.030)


def test_a_discarded_candidate_leaves_no_trace():
    m = model()
    q = press_known(m, side=1)
    before = m.command_wheel(q)
    m.command_wheel(q + 0.05)  # a candidate never sent
    assert m.command_wheel(q) == pytest.approx(before)


def test_off_to_on_keeps_this_ticks_reading_as_the_presteer_start():
    m = RealPlayModel(parse(entry()))
    m.segment(direction=1, loaded=True)  # off
    m.measured(0.0)
    m.segment(direction=1, loaded=False)  # on: the 0.0 reading starts the run
    q = 0.0
    while q < 0.080 - 1e-12:
        q = round(q + 0.002, 6)
        m.measured(q)
    assert m.contact_known


def test_segment_gate_per_condition():
    m = RealPlayModel(parse(entry()))
    assert m.segment(direction=1, loaded=False) is True
    assert m.active
    assert m.segment(direction=1, loaded=True) is False
    assert not m.active
    assert m.segment(direction=-1, loaded=True) is False
    assert m.segment(direction=1, loaded=True) is False
    assert [w["condition"] for w in m.warnings] == ["loaded_forward", "loaded_reverse"]  # once per condition


def test_an_off_segment_leaves_the_contact_unknown():
    m = RealPlayModel(parse(entry()))
    m.segment(direction=1, loaded=False)
    q = press_known(m, side=1)
    m.segment(direction=1, loaded=True)
    assert not m.active
    assert m.motor_target(0.1, q) == pytest.approx(0.1)  # off: the target unchanged
    m.segment(direction=1, loaded=False)
    assert m.active and not m.contact_known


def test_record():
    m = model()
    r = m.record()
    assert r["half_up_rad"] == 0.040 and r["active"] is True and r["contact_known"] is False
    assert math.isfinite(r["ceiling_rad"][1])


def real_kinematics():
    from pathlib import Path

    from forklift_core.plant.kinematics import RealKinematics
    from forklift_core.plant.real_vehicle import load_real_vehicle

    return RealKinematics(load_real_vehicle(Path(__file__).resolve().parents[3] / "config/real/vehicle.yaml"))


def test_kinematics_without_play_is_unchanged():
    kin = real_kinematics()
    assert kin.play is None
    d = kin.command(0.2, 0.3)
    out = kin.finalize(d, [0.2])
    assert out.curvature_inv_m == pytest.approx(kin.cfg.steering.curvature(0.2))


def test_kinematics_wheel_speeds_on_the_command_wheel_when_active():
    kin = real_kinematics()
    kin.play = model()
    q = press_known(kin.play, side=1)  # the wheel at q - 0.040
    d = kin.command(0.2, 0.3)
    kin.finalize(d, [q])
    out = kin.finalize(d, [0.2 + 0.040])  # the inverse's motor command for a 0.2 wheel target
    assert out.steering_rad == (pytest.approx(0.240),)
    assert out.curvature_inv_m == pytest.approx(kin.cfg.steering.curvature(0.2))
    left, right = out.wheel_rates_rad_s
    assert right > left  # a left turn still


def test_kinematics_off_segment_reads_the_motor_q():
    kin = real_kinematics()
    kin.play = model()
    kin.play.segment(direction=1, loaded=True)  # not listed: off
    out = kin.finalize(kin.command(0.2, 0.3), [0.24])
    assert out.curvature_inv_m == pytest.approx(kin.cfg.steering.curvature(0.24))


def test_kinematics_contact_unknown_reads_the_motor_q():
    kin = real_kinematics()
    kin.play = model()
    out = kin.finalize(kin.command(0.2, 0.3), [0.24])
    assert out.curvature_inv_m == pytest.approx(kin.cfg.steering.curvature(0.24))


def test_command_wheel_starts_from_the_measured_estimate():
    m = model()
    q = press_known(m, side=1)
    assert m.command_wheel(q) == pytest.approx(q - 0.040)


def test_play_for_vehicle_reads_the_config():
    from forklift_core.plant.real_play import play_for_vehicle

    cfg = real_kinematics().cfg
    c = play_for_vehicle(entry(), cfg)
    lo, hi = cfg.auto_command_curvature_range
    assert c.ceiling_rad == pytest.approx((cfg.steering.angle(lo) - 0.030, cfg.steering.angle(hi) + 0.040))


def test_refused_when_the_map_end_leaves_no_room_past_the_cap():
    import sys
    from pathlib import Path

    from forklift_core.plant.real_play import play_for_vehicle
    from forklift_core.plant.real_vehicle import real_vehicle_from_mapping

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from test_real_vehicle import CHASSIS, mapping

    cfg = real_vehicle_from_mapping(mapping(), CHASSIS)  # the old +-0.237 map: the cap's angle sits at its end
    with pytest.raises(ValueError):
        play_for_vehicle(entry(), cfg)


def test_a_reading_before_a_loss_never_counts_toward_the_presteer():
    m = RealPlayModel(parse(entry()))
    m.segment(direction=1, loaded=True)  # off
    m.measured(-0.080)
    m.lost()
    m.segment(direction=1, loaded=False)  # on
    m.measured(0.0)
    assert not m.contact_known


def test_a_discarded_reversal_candidate_leaves_the_next_target_unchanged():
    m = model()
    q = press_known(m, side=1)
    w = m.wheel(q)
    first = m.motor_target(w + 0.06, q)
    m.motor_target(w - 0.2, q)  # a reversal candidate never sent
    assert m.motor_target(w + 0.06, q) == pytest.approx(first)
    assert m.motor_target(w + 0.002, q) == pytest.approx(w + 0.002 + 0.040)  # inside the band: the touching side


def test_inside_the_band_between_the_contacts_the_motor_holds():
    m = model()
    q = press_known(m, side=1)
    w = m.wheel(q)
    m.measured(q - 0.0015)  # one count back: off the up contact, the wheel unchanged
    assert m.side == 0
    assert m.motor_target(w - 0.003, q - 0.0015) == pytest.approx(q - 0.0015)


UNMEASURED = dict(half_up_rad=0.045, half_down_rad=0.045, full_play_upper_rad=0.117,
                  evidence={**entry()["evidence"], "e_up_rad": 0.045, "e_down_rad": 0.045, "cross_check": None},
                  provenance={"source": "seen_2026_12_08", "measured": False, "until": "remeasured"})


def test_a_value_not_measured_says_so_and_claims_no_cross_check():
    """The day the play could not be measured (order sheet, "before the pallet" item 1): 0.045 rad from 12-08's look."""
    c = parse(entry(**UNMEASURED))
    assert c.half_up_rad == 0.045 and not c.measured
    assert parse(entry()).measured
    with pytest.raises(ValueError):  # a measured entry still needs row 4a's verdict
        parse(entry(evidence={**entry()["evidence"], "cross_check": None}))


@pytest.mark.parametrize("bad", [
    {"half_down_rad": 0.030},  # a guess knows no sides
    {"full_play_upper_rad": 0.090},  # nor how wide the play is: the widest the bounds assume
    {"evidence": {**UNMEASURED["evidence"], "e_up_rad": 0.010}},  # nor that it is near: no play at all is in its error
])
def test_a_value_not_measured_claims_no_more_than_it_knows(bad):
    with pytest.raises(ValueError):
        parse(entry(**{**UNMEASURED, **bad}))
