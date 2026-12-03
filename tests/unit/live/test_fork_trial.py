"""The fork fit trial (docs/design/2026-12-04-p8a2b-fork-trial-input.md 3): the real forks as the gauge -- the common
lateral clearance m, its reference shift d_c, the verified depth, the blades' maximum reach and the depth line, and
what makes the trial unusable."""

import math

import pytest

from forklift_core.live import fork_trial as ft

BLADES = [(0.095, 0.040), (-0.095, 0.040)]  # (y_m, width_m), left first
TOP = 0.0525


def trial(**over):
    t = {"pallet_id": "P1", "depth_line_mm": 312.0, "lift_height_m": 0.012,
         "fork": {"y_m": [0.095, -0.095], "width_m": [0.040, 0.040], "top_m": TOP},
         "faces": {"A": {"fit": "in", "moves_mm": [5.0, 5.5, 4.0, 4.5], "retreat_mm": [0.5, 1.0]},
                   "B": {"fit": "in", "moves_mm": [4.5, 5.0, 4.0, 4.0], "retreat_mm": [1.0, 0.5]}}}
    t.update(over)
    return t


KW = {"blades": BLADES, "top_m": TOP, "lift_height_m": 0.010, "lift_tol_m": 0.005, "max_reach_m": 0.300}


def test_common_clearance_verified_depth_and_reference_shift():
    r = ft.judge(ft.parse(trial()), **KW)
    assert r.m_m == pytest.approx(0.002)  # the smallest of eight (4.0 mm) less 2 mm
    assert r.d_c_m == pytest.approx(0.0)  # symmetric blades: the trial centre is the rear axle's
    assert r.m_eff_m == pytest.approx(0.002)
    assert r.usable_depth_m == pytest.approx(0.312 - 0.001 - 0.002)
    assert r.ready and r.not_ready == [] and r.pallet_id == "P1"
    assert len(r.fork_sha12) == 12


def test_an_offset_blade_pair_shifts_the_reference():
    blades = [(0.105, 0.040), (-0.085, 0.040)]  # 10 mm to the left
    t = trial(fork={"y_m": [0.105, -0.085], "width_m": [0.040, 0.040], "top_m": TOP})
    r = ft.judge(ft.parse(t), **{**KW, "blades": blades})
    assert r.d_c_m == pytest.approx(0.010)
    assert r.m_eff_m == pytest.approx(0.002 - 0.010)
    assert "m_eff_negative" in r.not_ready


def test_max_reach_uses_the_outermost_blade_corner():
    reach = ft.max_reach_m(0.300, along_error_m=0.010, yaw_max_deg=3.0, blades=BLADES)
    assert reach == pytest.approx(0.310 + 0.115 * math.sin(math.radians(3.0)))
    assert ft.max_reach_m(0.300, along_error_m=0.010, yaw_max_deg=-3.0, blades=BLADES) == pytest.approx(reach)
    assert ft.depth_line_mm(reach) == pytest.approx(reach * 1000 + 4.0)


@pytest.mark.parametrize("change,code", [
    (lambda t: t["faces"].pop("B"), "trial_invalid:faces"),
    (lambda t: t["faces"]["A"].update(moves_mm=[5.0, 5.5, 4.0]), "trial_invalid:A:moves_mm"),
    (lambda t: t["faces"]["A"].update(retreat_mm=[0.5]), "trial_invalid:A:retreat_mm"),
    (lambda t: t["faces"]["A"].update(fit="maybe"), "trial_invalid:A:fit"),
    (lambda t: t.pop("pallet_id"), "trial_invalid:keys"),
    (lambda t: t["fork"].pop("top_m"), "trial_invalid:fork"),
])
def test_a_malformed_trial_is_refused(change, code):
    t = trial()
    change(t)
    with pytest.raises(ft.ForkTrialRefused) as e:
        ft.parse(t)
    assert e.value.code == code


@pytest.mark.parametrize("change,reason", [
    (lambda t: t["faces"]["A"].update(moves_mm=[5.0, 7.5, 4.0, 4.5]), "trial_rotated:A:left"),
    (lambda t: t["faces"]["B"].update(retreat_mm=[2.5, 0.5]), "trial_retreat:B"),
    (lambda t: t["faces"]["B"].update(fit="stuck"), "stuck:B"),
    (lambda t: t["fork"].update(y_m=[0.096, -0.095]), "fork_changed"),
    (lambda t: t.update(lift_height_m=0.020), "lift_height"),
    (lambda t: t.update(depth_line_mm=302.0), "depth_short"),  # usable 0.299 < reach 0.300
])
def test_what_makes_a_trial_unusable(change, reason):
    t = trial()
    change(t)
    r = ft.judge(ft.parse(t), **KW)
    assert not r.ready and reason in r.not_ready


def test_without_a_lift_tolerance_the_height_is_unknown():
    r = ft.judge(ft.parse(trial()), **{**KW, "lift_tol_m": None})
    assert "lift_height_unknown" in r.not_ready


def test_a_sub_rounding_fork_difference_is_the_same_configuration():
    t = trial(fork={"y_m": [0.0952, -0.0948], "width_m": [0.0401, 0.040], "top_m": 0.0526})
    assert "fork_changed" not in ft.judge(ft.parse(t), **KW).not_ready


def test_operating_check_uses_m_eff():
    r = ft.judge(ft.parse(trial()), **KW)
    assert ft.lateral_fits(r, offset_m=0.0005, yaw_deg=0.05, budget_m=0.001)
    assert not ft.lateral_fits(r, offset_m=0.0005, yaw_deg=0.2, budget_m=0.001)  # 0.2 deg over 312 mm ~ 1.1 mm


def test_without_the_operating_lift_height_it_is_unknown():
    r = ft.judge(ft.parse(trial()), **{**KW, "lift_height_m": None})
    assert "lift_height_unknown" in r.not_ready and "lift_height" not in r.not_ready


def test_without_the_fork_configuration_in_use_the_binding_is_unknown():
    """No measured blades or top given: the trial cannot be bound to the forks in use (never read as the same)."""
    for kw in ({"blades": None}, {"top_m": None}):
        r = ft.judge(ft.parse(trial()), **{**KW, **kw})
        assert "fork_unknown" in r.not_ready and "fork_changed" not in r.not_ready
