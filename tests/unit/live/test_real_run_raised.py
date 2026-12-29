"""17-a (docs/plans/2026-12-08-real-raised-surface-17a.md 1.2): the real run's preparation of a raised pick -- the frozen
lift plan from the S10-A surfaces, the chassis URDF's blades and vehicle.yaml's lift travel, and the run-time budget's
extra lift time."""
from __future__ import annotations

from types import SimpleNamespace

import pytest

from forklift_core.live import real_lift_plan as rlp
from forklift_core.live import real_run as rr
from forklift_core.live.real_assembly import AssemblyRefused

URDF = rr.REPO / "sim/models/dls08_measured/forklift.urdf"
VEHICLE = rr.REPO / "config/real/vehicle.yaml"
SETTINGS = {"lift_target_m": 0.20, "lift_rate_mps": 0.02}


def cfg(pick, drop=0.0):
    return SimpleNamespace(pallet_surface_m=pick, destination_surface_m=drop)


def test_the_measured_chassis_blades_are_the_bundled_heights():
    assert rr.fork_blade_heights_m(URDF) == pytest.approx((0.0275, 0.0525))


def test_a_floor_job_reads_nothing_and_has_no_plan(tmp_path):
    out = rr.raised_lift(cfg(0.0), tmp_path / "missing.urdf", tmp_path / "missing.yaml", SETTINGS)
    assert out.plan is None and out.warnings == []


def test_a_conveyor_pick_freezes_its_plan_with_the_blades_and_the_input_hash():
    out = rr.raised_lift(cfg(0.13), URDF, VEHICLE, SETTINGS)
    assert out.plan.pick_command_m == pytest.approx(0.13) and out.plan.carry_command_m == pytest.approx(0.24)
    assert len(out.record["measurements_sha256"]) == 64 and out.record["stroke_m"] == 0.25
    assert len(out.blades_xy) == 2 and all(len(b) == 4 for b in out.blades_xy)
    assert out.warnings[0]["kind"] == "raised_surface_real"


@pytest.mark.parametrize(("pick", "drop", "reason"), [(0.20, 0.0, "lift_plan:surface_too_high"),
                                                      (0.0, 0.20, "lift_plan:")])
def test_what_the_real_lift_cannot_do_is_refused(pick, drop, reason):
    with pytest.raises(AssemblyRefused) as e:
        rr.raised_lift(cfg(pick, drop), URDF, VEHICLE, SETTINGS)
    assert reason in str(e.value)


def test_unreadable_inputs_of_a_raised_job_are_refused(tmp_path):
    with pytest.raises(AssemblyRefused, match="lift_plan:inputs_unreadable"):
        rr.raised_lift(cfg(0.13), URDF, tmp_path / "missing.yaml", SETTINGS)


def test_the_budget_adds_the_raised_lift_time_at_the_board_rate():
    plan = rr.raised_lift(cfg(0.13), URDF, VEHICLE, SETTINGS)
    prep = SimpleNamespace(lift=plan, data={"lift_target_m": 0.20, "lift_rate_mps": 0.06})
    # 0.13 m up at the stand, then 0.04 m above lift_target_m up and down, at min(0.06, board 0.02) m/s
    assert rr.raised_extra_s(prep) == pytest.approx((0.13 + 2 * 0.04) / rlp.BOARD_LIFT_RATE_MPS)
    assert rr.raised_extra_s(SimpleNamespace(lift=rlp.RealLift(), data={})) == 0.0
    assert rr.raised_extra_s(SimpleNamespace(lift=None, data={})) == 0.0


def test_the_precheck_judges_a_raised_pick_as_the_operating_run_does(tmp_path):
    """Codex 17-a impl r1 P2-4: the real --precheck names the raised plan's refusals and its C11 carry proof."""
    import yaml

    base = yaml.safe_load((rr.REPO / "config/real/s10a_hil.yaml").read_text())
    settings = tmp_path / "autonomy.yaml"
    settings.write_text(yaml.safe_dump({"lift_target_m": 0.20, "lift_rate_mps": 0.02}))

    def s10a(pick, drop=0.0):
        d = dict(base, pallet=dict(base["pallet"], surface_m=pick), destination=dict(base["destination"], surface_m=drop))
        p = tmp_path / f"s10a_{pick}_{drop}.yaml"
        p.write_text(yaml.safe_dump(d))
        return p

    good = {"hold": [{"raised_cm": 24.5, "state_lift_m": 0.245}]}
    assert rr.precheck_lift_refusal(s10a(0.0), settings, VEHICLE, None) == []
    assert rr.precheck_lift_refusal(s10a(0.13), settings, VEHICLE, None) == ["precondition:C11:lift:carry_unproven"]
    assert rr.precheck_lift_refusal(s10a(0.13), settings, VEHICLE, good) == []
    assert rr.precheck_lift_refusal(s10a(0.13, 0.13), settings, VEHICLE, good) == []
    # a drop only the very top clears: registered with the site as well as sent from the page (docs/plans/2026-12-29-drop-height.md)
    timed = rr.REPO / "config/real/lift_timed.yaml"
    assert rr.precheck_lift_refusal(s10a(0.0, 0.20), settings, VEHICLE, None) == ["lift_plan:surface_too_high"]
    assert rr.precheck_lift_refusal(s10a(0.0, 0.20), settings, VEHICLE, None, by_time=True, timed_path=timed) == []
    assert rr.precheck_lift_refusal(s10a(0.0, 0.23), settings, VEHICLE, None, by_time=True, timed_path=timed) == ["lift_plan:surface_too_high"]
