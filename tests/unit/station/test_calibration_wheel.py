"""wheel-radius arithmetic (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4): three straight runs between tape
marks, markers at stops, runs with reverse counts, count jumps or slip excluded before the spread."""

import math

import pytest

from forklift_core.station import calibration as cal
from forklift_core.station.calibration import CalibrationRefused

CPR = (327680, 327680)
R_TRUE = (0.0635, 0.0640)


def _trial(distance=2.0, *, record="r1", t0=0, radii=R_TRUE, reverse_at=None, jump_at=None, steer=0.0, boot=7,
           still_s=1.5, move_s=10.0, dt_s=0.02):
    """STATE rows of one straight run: still, move ``distance``, still; markers in the still parts."""
    states, n_still, n_move = [], int(still_s / dt_s), int(move_s / dt_s)
    total = [distance / (2 * math.pi * r) * c for r, c in zip(radii, CPR, strict=True)]
    k = 0
    for phase, count in (("a", n_still), ("m", n_move), ("b", n_still)):
        for i in range(count):
            frac = 0.0 if phase == "a" else 1.0 if phase == "b" else (i + 1) / n_move
            cl, cr = (int(round(1000 + t * frac)) for t in total)
            if reverse_at is not None and k == reverse_at:
                cl -= 5000  # more than one step (~3.3k counts): a real step backwards
            if jump_at is not None and k == jump_at:
                cl += 400000
            states.append({"host_ns": t0 + int(k * dt_s * 1e9), "mcu_time_us": int(k * dt_s * 1e6), "boot_id": boot,
                           "wheel_count_left": cl % 2**32, "wheel_count_right": cr % 2**32,
                           "steering_rad": steer, "fault_flags": []})
            k += 1
    start_ns = t0 + int((still_s / 2) * 1e9)
    end_ns = t0 + int((still_s + move_s + still_s / 2) * 1e9)
    return cal.WheelTrial(record=record, states=states, start_ns=start_ns, end_ns=end_ns, distance_m=distance)


KW = {"counts_per_rev": CPR, "speed_max_mps": 0.5, "nominal_radius_m": 0.0635, "model_radius_m": 0.0635}


def test_wheel_radius_from_three_runs():
    res = cal.wheel_radius([_trial(), _trial(record="r2"), _trial(record="r3")], **KW)
    assert res.left == pytest.approx(R_TRUE[0], rel=1e-4) and res.right == pytest.approx(R_TRUE[1], rel=1e-4)
    assert res.used == 3 and res.excluded == ()


def test_wheel_radius_across_a_count_wrap():
    t = _trial()
    for s in t.states:
        s["wheel_count_left"] = (s["wheel_count_left"] + 2**32 - 5000) % 2**32
    res = cal.wheel_radius([t, _trial(record="r2"), _trial(record="r3")], **KW)
    assert res.left == pytest.approx(R_TRUE[0], rel=1e-4)


def test_reverse_jump_and_slip_trials_are_excluded_before_the_spread():
    good = [_trial(record=f"g{i}") for i in range(3)]
    bad = [_trial(record="rev", reverse_at=200), _trial(record="jump", jump_at=200),
           _trial(record="slip", radii=(0.0635 * 1.03, 0.0640))]
    res = cal.wheel_radius(good + bad, **KW)
    assert res.used == 3
    assert sorted(code for _rec, code in res.excluded) == ["count_jump", "reverse", "slip"]


def test_too_few_valid_runs_are_refused():
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([_trial(), _trial(record="r2"), _trial(record="rev", reverse_at=200)], **KW)
    assert e.value.code == "too_few_trials"


def test_the_same_segment_twice_is_refused():
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([_trial(), _trial(), _trial(record="r3")], **KW)
    assert e.value.code == "duplicate_segment"


def test_a_marker_not_at_a_stop_is_refused():
    t = _trial()
    t = cal.WheelTrial(record=t.record, states=t.states, start_ns=t.start_ns + int(1.0e9), end_ns=t.end_ns,
                       distance_m=t.distance_m)  # the start marker inside the run
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([t, _trial(record="r2"), _trial(record="r3")], **KW)
    assert e.value.code == "marker_not_stopped"


@pytest.mark.parametrize("change,code", [({"steer": math.radians(2.0)}, "steering"), ({"distance": 1.5}, "too_short")])
def test_run_conditions(change, code):
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([_trial(**change), _trial(record="r2"), _trial(record="r3")], **KW)
    assert e.value.code == code


def test_another_boot_inside_the_run_is_refused():
    t = _trial()
    for s in t.states[300:]:
        s["boot_id"] = 8
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([t, _trial(record="r2"), _trial(record="r3")], **KW)
    assert e.value.code == "boot_changed"


def test_spread_over_one_percent_is_refused():
    runs = [_trial(record="a"), _trial(record="b", radii=(0.0635 * 1.008, 0.0640 * 1.008)),
            _trial(record="c", radii=(0.0635 * 0.996, 0.0640 * 0.996))]
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius(runs, **KW)
    assert e.value.code == "spread"


def test_a_gap_in_mcu_time_inside_the_run_is_refused():
    t = _trial()
    del t.states[200:230]  # 0.6 s of STATE missing in the middle of the move
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([t, _trial(record="r2"), _trial(record="r3")], **KW)
    assert e.value.code == "mcu_gap"


def test_four_state_rows_round_the_markers_are_not_a_run():
    """Codex round 1 P2-8: two rows at each marker and nothing between passed as a still, straight run."""
    t = _trial()
    near = [s for s in t.states if abs(s["host_ns"] - t.start_ns) <= 0.02e9 or abs(s["host_ns"] - t.end_ns) <= 0.02e9]
    thin = cal.WheelTrial(record="thin", states=near, start_ns=t.start_ns, end_ns=t.end_ns, distance_m=2.0)
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([thin, _trial(record="r2"), _trial(record="r3")], **KW)
    assert e.value.code == "marker_not_stopped"


def test_a_marker_needs_still_rows_on_both_sides():
    t = _trial()
    kept = [s for s in t.states if not (t.start_ns < s["host_ns"] <= t.start_ns + 0.5e9)]
    one_side = cal.WheelTrial(record="one", states=kept, start_ns=t.start_ns, end_ns=t.end_ns, distance_m=2.0)
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([one_side, _trial(record="r2"), _trial(record="r3")], **KW)
    assert e.value.code == "marker_not_stopped"


def test_left_right_ratio_far_from_one_is_warned_and_written_even_when_every_run_agrees():
    """A slip repeated on one side in every run is not caught by the runs' median: the same tyre on both sides
    rolls within 3 %, so more points at slip or a wrong tyre -- warned, written anyway (lead 2026-12-08: a real tyre
    difference would never pass by driving again)."""
    radii = (0.0635, 0.0635 * 1.05)
    res = cal.wheel_radius([_trial(record=f"r{i}", radii=radii) for i in range(3)], **KW)
    assert [w[0] for w in res.warnings] == ["left_right_ratio"]
    assert res.left == pytest.approx(radii[0], rel=1e-3) and res.right == pytest.approx(radii[1], rel=1e-3)


# --- Codex 5a round 2 P2-4: the left/right check symmetric, and both radii held to the model's nominal ---------------
@pytest.mark.parametrize("radii", [(0.0635, 0.0635 * 1.0305), (0.0635 * 1.0305, 0.0635)])
def test_the_left_right_check_does_not_depend_on_which_side_is_larger(radii):
    """|left - right| over their mean: 3.0 % warned whichever side it is (left/right - 1 let 2.96 % through one way)."""
    res = cal.wheel_radius([_trial(record=f"r{i}", radii=radii) for i in range(3)], **KW)
    assert [w[0] for w in res.warnings] == ["left_right_ratio"]


@pytest.mark.parametrize("radii", [(0.0635, 0.0635 * 1.029), (0.0635 * 1.029, 0.0635)])
def test_a_left_right_difference_inside_the_bound_is_kept_either_way(radii):
    res = cal.wheel_radius([_trial(record=f"r{i}", radii=radii) for i in range(3)], **KW)
    assert res.left == pytest.approx(radii[0], rel=1e-3) and res.right == pytest.approx(radii[1], rel=1e-3)
    assert res.warnings == ()


@pytest.mark.parametrize("scale", [0.88, 1.12])
def test_both_radii_far_from_the_nominal_are_warned_and_written(scale):
    """Both sides 12 % off together: the left/right check passes, but a wrong taped distance or counts-per-rev does
    that, not a tyre (the model's nominal radius within 10 %) -- warned, written anyway (lead 2026-12-08)."""
    radii = (0.0635 * scale, 0.0635 * scale)
    res = cal.wheel_radius([_trial(record=f"r{i}", radii=radii) for i in range(3)], **KW)
    assert [w[0] for w in res.warnings] == ["nominal_mismatch"] and res.left == pytest.approx(radii[0], rel=1e-3)



def test_the_ten_percent_band_is_held_to_the_chassis_model_not_a_previous_calibration():
    """Codex 5a round 3 P2-1: a calibration already stored (0.9 x) sets the jump limit's radius, but the band stays on
    the chassis model's measured radius -- 0.88 x it is refused even though it is within 10 % of the stored one."""
    radii = (0.0635 * 0.88, 0.0635 * 0.88)
    res = cal.wheel_radius([_trial(record=f"r{i}", radii=radii) for i in range(3)],
                           **{**KW, "nominal_radius_m": 0.0635 * 0.9})
    assert [w[0] for w in res.warnings] == ["nominal_mismatch"]


# --- lead 2026-12-08: only the wheels' own fault bits refuse a run -------------------------------------------------
def _with_faults(trial, names):
    states = [{**st, "fault_flags": list(names)} for st in trial.states]
    return cal.WheelTrial(record=trial.record, states=states, start_ns=trial.start_ns, end_ns=trial.end_ns,
                          distance_m=trial.distance_m)


@pytest.mark.parametrize("bit", sorted(cal.WHEEL_FAULTS))
def test_a_wheel_fault_bit_in_the_run_refuses_it(bit):
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius([_with_faults(_trial(), [bit]), _trial(record="r2"), _trial(record="r3")], **KW)
    assert e.value.code == "wheel_fault" and bit in e.value.detail


def test_other_fault_bits_are_recorded_not_refused():
    """A lift KTH without its sensor (the 12-07 desk rehearsal's LIFT_SENSOR_INVALID) or a lift range bit says
    nothing about the wheels' counts: the radius is written and the bits are listed."""
    runs = [_with_faults(_trial(record=f"r{i}"), ["LIFT_SENSOR_INVALID", "LIFT_OUT_OF_RANGE"]) for i in range(3)]
    res = cal.wheel_radius(runs, **KW)
    assert res.left == pytest.approx(R_TRUE[0], rel=1e-4) and res.warnings == ()
    assert res.faults_seen == ("LIFT_OUT_OF_RANGE", "LIFT_SENSOR_INVALID")


def test_an_invalid_steering_sensor_skips_the_steering_check_and_says_so():
    """STEER_SENSOR_INVALID: its reading cannot show the wheels straight, so a reading off by 2 degrees does not
    refuse the run; the run is warned steering_unchecked (the 1 % spread and the slip check still stand)."""
    steer = math.radians(2.0)
    runs = [_with_faults(_trial(record=f"r{i}", steer=steer), ["STEER_SENSOR_INVALID"]) for i in range(3)]
    res = cal.wheel_radius(runs, **KW)
    assert [w[0] for w in res.warnings] == ["steering_unchecked"] * 3
    assert res.faults_seen == ("STEER_SENSOR_INVALID",)


def test_one_invalid_steering_row_does_not_wave_the_valid_rows_through():
    """Codex S8 round 1 P2: valid rows 2 degrees off between the marks and one STEER_SENSOR_INVALID row after the end
    mark -- the valid rows are still held to 1 degree and the run is refused."""
    runs = []
    for i in range(3):
        t = _trial(record=f"r{i}", steer=math.radians(2.0))
        states = [dict(st) for st in t.states]
        states[-1]["fault_flags"] = ["STEER_SENSOR_INVALID"]
        runs.append(cal.WheelTrial(record=t.record, states=states, start_ns=t.start_ns, end_ns=t.end_ns,
                                   distance_m=t.distance_m))
    with pytest.raises(CalibrationRefused) as e:
        cal.wheel_radius(runs, **KW)
    assert e.value.code == "steering"


def test_a_slip_excluded_runs_other_fault_bits_are_still_recorded():
    """Codex S8 round 1 P3: four runs, one left out as slip; its lift bit is recorded with the used runs'."""
    slipped = _with_faults(_trial(record="r3", radii=(0.0635, 0.0640 * 1.05)), ["LIFT_OUT_OF_RANGE"])
    res = cal.wheel_radius([_trial(record=f"r{i}") for i in range(3)] + [slipped], **KW)
    assert res.excluded == (("r3", "slip"),) and res.faults_seen == ("LIFT_OUT_OF_RANGE",)
