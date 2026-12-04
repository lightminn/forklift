"""A raised slam job's perception evidence in the mission core (docs/plans/2026-12-04-lift-height-a2b-perception.md
2.3, 2.5; test 6): the far reference fixed in odom with its generation at the adopted far stop, the near capture's
tilt and generation checks and its expected site from that reference, and the inheritance judged before the near
pose replaces the target. Floor jobs never reach any of it."""
from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from forklift_core.localization.slam_pose import compose, invert
from forklift_core.mission.core import NEAR_EXPECTED_RADIUS_M, MissionCore
from forklift_core.mission.lift_plan import LiftGeometry, PocketBand, SagModel, plan_lift
from forklift_core.mission.state import MissionState

GEOMETRY = LiftGeometry(blade_bottom_m=0.0275, blade_top_m=0.0525, stroke_m=0.28, end_margin_m=0.01)
EPAL6 = PocketBand(floor_m=0.022, ceiling_m=0.100)
SAG = SagModel(carriage_kg=1.6, stiffness_n_per_m=4000.0)


def plan(pick=0.13, drop=0.13):
    return plan_lift(pick, drop, geometry=GEOMETRY, band=EPAL6, load_kg=4.93, sag=SAG, base_carry_m=0.20)


def make(*, lift_plan=None, far=True, slam=None, window=None, odom_base=(0.0, 0.0, 0.0)):
    io = {"window": window or {"exceeded": False, "max_tilt_rad": 0.0, "samples": []}, "odom": odom_base,
          "required": []}

    def require(ok, reason):
        io["required"].append((bool(ok), reason))
        if not ok:
            raise RuntimeError(reason)

    hooks = SimpleNamespace(require=require, raised_tilt_window=lambda: io["window"],
                            slam_odom_base=lambda: io["odom"], far_recognition=(lambda *a: None) if far else None,
                            wall=None, grid_world=None, grid_kwargs=None, plan_transport=None, echo=lambda *a: None)
    options = SimpleNamespace(lift_plan=lift_plan, planner_config=None, travel_config=None, scenario=None,
                              pickup_bounds=None, return_to_pose=None, adapter=None, near_tracking=None,
                              repeat_captures=0, repeat_at_attempt=None, extra_views=False)
    core = MissionCore(MissionState(phase="observe", phase_started=0.0), state={"transitions": []}, obstacle=None,
                       slam=slam, pocket={"check": None}, paths={}, trackers={}, geometry=SimpleNamespace(),
                       settings={}, pallet_geometry=None, hooks=hooks, near=None, options=options)
    return core, io


def far_attempt(*, capture=True, exceeded=False, odom_base=(1.0, 0.5, 0.3), centre=(2.4, 0.1), yaw=0.05):
    rec = {"used": {"pallet_centre_m": [*centre, 0.2], "insertion_yaw_rad": yaw}}
    if capture:
        rec["raised_capture"] = {"odom_base": list(odom_base), "tilt_exceeded": exceeded,
                                 "tilt_window": {"max_tilt_rad": 0.002 if exceeded else 0.0}}
    return {"recognition": rec}


VALID = SimpleNamespace(status="valid")


def test_a_floor_job_or_a_truth_run_has_no_raised_perception():
    assert make(lift_plan=None)[0]._raised_perception() is None
    assert make(lift_plan=plan(0.0, 0.0))[0]._raised_perception() is None
    assert make(lift_plan=plan(), far=False)[0]._raised_perception() is None  # no far recognition: a truth run
    assert make(lift_plan=plan())[0]._raised_perception() is not None


def test_the_adopted_far_stop_fixes_the_reference_in_odom_with_its_generation():
    core, _ = make(lift_plan=plan(), slam={"odom_generation": 3})
    core._raised_far_adopted(far_attempt(), 2, VALID)
    ev = core.state["support_evidence"]
    assert ev["far_attempt"] == 2 and ev["generation"] == 3 and ev["near"] == [] and ev["verdict"] is None
    assert ev["far_ref_odom"] == pytest.approx(list(compose((1.0, 0.5, 0.3), (2.4, 0.1, 0.05))))


@pytest.mark.parametrize("attempt, why", [(far_attempt(capture=False), "no_raised_capture"),
                                          (far_attempt(exceeded=True), "tilt")])
def test_a_far_stop_without_its_capture_or_over_the_tilt_limit_ends_before_adoption(attempt, why):
    core, io = make(lift_plan=plan())
    with pytest.raises(RuntimeError, match="surface:support_unverified"):
        core._raised_far_adopted(attempt, 1, VALID)
    ev = core.state["support_evidence"]
    assert ev["stops"][-1]["why"] == why and ev["verdict"] == "support_unverified"
    assert "far_ref_odom" not in ev  # no target fixed (no retry: the mission has ended)


def test_an_invalid_far_stop_fixes_nothing():
    core, _ = make(lift_plan=plan())
    core._raised_far_adopted(far_attempt(), 1, SimpleNamespace(status="no_detection"))
    assert "support_evidence" not in core.state


def _adopted(core, odom_base=(1.0, 0.5, 0.3)):
    core._raised_far_adopted(far_attempt(odom_base=odom_base), 1, VALID)


def test_the_near_site_is_the_far_reference_in_the_capture_base():
    core, io = make(lift_plan=plan(), slam={"odom_generation": 0})
    _adopted(core)
    io["odom"] = (1.9, 0.6, 0.25)  # the truck drove on in odom
    attempt = {}
    site, ref = core._raised_near_site(attempt, 2)
    want = compose(invert((1.9, 0.6, 0.25)), core.state["support_evidence"]["far_ref_odom"])
    assert (site.x_m, site.y_m) == pytest.approx(want[:2]) and site.yaw_rad == pytest.approx(want[2])
    assert ref == pytest.approx((site.x_m, site.y_m, site.yaw_rad)) and site.radius_m == NEAR_EXPECTED_RADIUS_M
    assert attempt["raised_tilt"] == io["window"]


def test_a_slam_correction_alone_leaves_the_near_site_unchanged():
    """A map correction of 0.16 m between the far and the near capture moves map_from_odom only: the reference lives
    in odom, so the expected site (and the 0.20 m inheritance around it) is where it was (generation kept)."""
    core, io = make(lift_plan=plan(), slam={"odom_generation": 0, "map_from_odom": (0.0, 0.0, 0.0)})
    _adopted(core)
    io["odom"] = (1.9, 0.6, 0.25)
    before = core._raised_near_site({}, 2)[1]
    core.slam["map_from_odom"] = (0.16, 0.0, 0.0)
    assert core._raised_near_site({}, 3)[1] == pytest.approx(before)


@pytest.mark.parametrize("setup, why", [
    ("tilt", "tilt"), ("no_far", "no_far_reference"), ("generation", "generation")])
def test_the_near_capture_ends_on_tilt_a_missing_reference_or_a_new_generation(setup, why):
    core, io = make(lift_plan=plan(), slam={"odom_generation": 0},
                    window={"exceeded": setup == "tilt", "max_tilt_rad": 0.002, "samples": []})
    if setup != "no_far":
        _adopted(core)
    else:
        core.state["support_evidence"] = {"near": []}
    if setup == "generation":
        core.slam["odom_generation"] = 1  # the odometry continuity token changed: the far evidence is dropped
    with pytest.raises(RuntimeError, match="surface:support_unverified"):
        core._raised_near_site({}, 2)
    assert core.state["support_evidence"]["stops"][-1]["why"] == why
    assert io["required"] == [(False, "surface:support_unverified")]  # one stop, before any detection


def test_a_refused_inheritance_installs_no_near_target():
    """Codex r2 P1-2: the inheritance is judged before the near pose replaces the target -- a refused one ends the
    mission with no perception record, no planning pickup and no approach path from the near pose."""
    core, io = make(lift_plan=plan(), slam={"odom_generation": 0})
    _adopted(core)
    attempt = {"near_inheritance": {"why": "several_hypotheses", "adopted_row": 0, "components": 2, "within": 2,
                                    "kept": False}}
    with pytest.raises(RuntimeError, match="surface:support_unverified"):
        core.observe_succeeded(5.0, (0.0, 0.0, 0.0), (0.0, 0.0), 0.0, attempt, 2, VALID, None, None, 10)
    assert "perception" not in core.state and "planning_pickup" not in core.pocket
    entry = core.state["support_evidence"]["near"][-1]
    assert entry == {"near_attempt": 2, "why": "several_hypotheses", "adopted_row": 0, "components": 2, "within": 2,
                     "applied": False}
    assert core.state["support_evidence"]["stops"][-1] is entry


def test_a_kept_inheritance_is_recorded_as_applied():
    core, io = make(lift_plan=plan(), slam={"odom_generation": 0})
    _adopted(core)
    attempt = {"near_inheritance": {"why": None, "adopted_row": 0, "components": 1, "within": 1, "kept": True}}
    try:
        core.observe_succeeded(5.0, (0.0, 0.0, 0.0), (0.0, 0.0), 0.0, attempt, 2, VALID, None, None, 10)
    except (AttributeError, TypeError):
        pass  # the stub options end the call after the check (the near target needs the real adapter)
    assert core.state["support_evidence"]["near"][-1]["applied"] is True
    assert "stops" not in core.state["support_evidence"] and not io["required"]
    assert math.isfinite(core.state["support_evidence"]["far_ref_odom"][0])
