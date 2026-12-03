"""A raised job in the batch runner (docs/plans/2026-12-03-lift-height-surfaces.md 2, 3, 7): the frozen LiftPlan from
the scene's supports, the chassis URDF and the run's settings, the stage-1 combination refusals, and the core's hooks
as functions of truth (sim/isaac/raised_job.py, Isaac-free)."""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim/isaac"))
sys.path.insert(0, str(ROOT))

import raised_job as RJ  # noqa: E402
from insertion_geometry import InsertionGeometry, read_fork_blades_m  # noqa: E402
from scene_file import Rectangle, load_scene  # noqa: E402

from forklift_core.perception.pallet_geometry import load_pallet_geometry  # noqa: E402
from tools import riibotics_isaac_scenes as tool  # noqa: E402

URDF = ROOT / "sim/models/dls08_measured/forklift.urdf"
EPAL_GEOMETRY = ROOT / "config/pallet_geometry_epal6.yaml"
SETTINGS = {"pallet_mass_kg": 4.93, "lift_target_m": 0.20}


def _load_mass(site, shape, *, setting_kg, engine_kg):
    assert engine_kg is None  # frozen before Isaac: no engine body yet
    return setting_kg, {"pallet_kg": setting_kg, "load_kg": 0.0, "setting_kg": setting_kg}


def _args(**kw):
    base = dict(forklift_urdf=URDF, pallet_geometry=EPAL_GEOMETRY,
                pallet_geometry_loaded=load_pallet_geometry(EPAL_GEOMETRY), live=False, session=False,
                near_tracking=False, pocket_check=False, bottom_deck_check="off", mission_commands=None,
                estop_probe=None, use_perception=False, recognition="off", slam_feedback=None,
                near_capture_expected="off")
    base.update(kw)
    return argparse.Namespace(**base)


@pytest.fixture(scope="module")
def scenes(tmp_path_factory):
    out = tmp_path_factory.mktemp("raised_scenes")
    built = {**tool.surface_scenes(), "conveyor": tool.scenes()["conveyor"]}
    loaded = {}
    for name, scene in built.items():
        path = out / f"{name}.json"
        path.write_text(json.dumps(tool.scene_record(name, scene), indent=1) + "\n")
        loaded[name] = load_scene(path)
    return loaded


def _freeze(scene, args=None, settings=None):
    return RJ.freeze(args or _args(), settings or SETTINGS, scene, site_loads=Path("unused"), load_mass=_load_mass)


def test_the_lift_geometry_comes_from_the_chassis_urdf():
    geometry, carriage_kg = RJ.read_lift_geometry(URDF)
    assert geometry.blade_bottom_m == pytest.approx(0.0275)
    assert geometry.blade_top_m == pytest.approx(0.0525)
    assert geometry.stroke_m == pytest.approx(0.28)
    assert geometry.end_margin_m == pytest.approx(0.01)
    assert carriage_kg == pytest.approx(1.6)


def test_the_sag_spring_is_the_isaac_lift_drives_one():
    """scene.configure_drives sets the lift drive's stiffness from the same constant the sag model reads."""
    text = (ROOT / "sim/isaac/scene.py").read_text()
    assert "raised_job.LIFT_DRIVE_STIFFNESS_N_PER_M" in text
    assert "4000.0 if is_lift" not in text
    assert RJ.LIFT_DRIVE_STIFFNESS_N_PER_M == 4000.0


def test_a_floor_job_freezes_nothing(scenes):
    assert _freeze(None) == (None, None)
    assert _freeze(scenes["conveyor"]) == (None, None)
    # the stage-1 refusals are a raised job's only: a floor job keeps every option it had
    assert _freeze(scenes["conveyor"], _args(near_tracking=True, live=True, pocket_check=True)) == (None, None)


def test_conveyor_raised_carries_at_0_27(scenes):
    plan, record = _freeze(scenes["conveyor_raised"])
    assert not plan.floor and plan.pick_m == pytest.approx(0.14) and plan.drop_m == pytest.approx(0.14)
    assert plan.carry_command_m == pytest.approx(0.27)  # the stroke's end less the margin (plan 4.1)
    assert plan.sag_empty_m == pytest.approx(1.6 * 9.81 / 4000)
    assert plan.sag_loaded_m == pytest.approx((1.6 + 4.93) * 9.81 / 4000)
    assert plan.rise_pick_m == pytest.approx(0.27 - plan.sag_loaded_m - (0.14 + 0.0475))  # 0.0665 (plan 2.2)
    assert plan.contact_offset_m == pytest.approx(0.0475)
    assert record["pick_source"] == "scene_support:conveyor_a" and record["drop_source"] == "scene_support:conveyor_b"
    assert record["shape"] == "epal6" and record["load_kg"] == pytest.approx(4.93)
    json.dumps(record)  # the result keeps it


def test_aisle_rack_level_picks_off_the_floor_and_carries_for_the_deck(scenes):
    plan, record = _freeze(scenes["aisle_rack_level"])
    assert plan.pick_m == 0.0 and plan.drop_m == pytest.approx(0.14) and plan.pick_command_m == 0.0
    assert plan.carry_command_m == pytest.approx(0.14 + 0.0475 + plan.sag_loaded_m + 0.065)  # 0.2685
    assert record["pick_source"] == "floor" and record["drop_source"] == "scene_support:rack_deck"


def test_a_support_too_high_for_the_load_is_refused_before_isaac(scenes, tmp_path):
    record = tool.scene_record("conveyor_raised", tool.surface_scenes()["conveyor_raised"])
    for s in record["supports"]:
        s["top_m"] = 0.16
    path = tmp_path / "high.json"
    path.write_text(json.dumps(record))
    with pytest.raises(RJ.RaisedJobRefused) as info:
        _freeze(load_scene(path))
    assert info.value.reason == "surface_too_high"
    assert info.value.detail["max_surface_m"] == pytest.approx(0.27 - (1.6 + 4.93) * 9.81 / 4000 - 0.0475 - 0.065)


@pytest.mark.parametrize("change, reason", [
    (dict(live=True), "surface_unsupported:live"),
    (dict(session=True), "surface_unsupported:session"),
    (dict(near_tracking=True), "surface_unsupported:near_tracking"),
    (dict(pocket_check=True), "surface_unsupported:pocket_check"),
    (dict(bottom_deck_check="on"), "surface_unsupported:bottom_deck"),
    (dict(bottom_deck_check="structure"), "surface_unsupported:bottom_deck"),
    (dict(mission_commands=Path("c.json")), "surface_unsupported:scheduled_commands"),
    (dict(estop_probe=[("transport", 3.0)]), "surface_unsupported:scheduled_commands"),
    (dict(use_perception=True), "surface_unsupported:no_far_recognition"),
    (dict(use_perception=True, recognition="far", slam_feedback=Path("s")), "surface_unsupported:near_unexpected"),
    (dict(use_perception=True, recognition="far", slam_feedback=Path("s"), near_capture_expected="on"),
     "surface_unsupported:perception"),
])
def test_stage_1_refuses_the_combinations_before_isaac(scenes, change, reason):
    with pytest.raises(RJ.RaisedJobRefused) as info:
        _freeze(scenes["conveyor_raised"], _args(**change))
    assert info.value.reason == reason


def test_the_refusal_words_are_registered():
    from forklift_core.mission import failures

    for word in ("surface_unsupported:session", "surface_unsupported:perception", "surface_too_high",
                 "surface:support_mismatch", "recovery_required:withdraw_contact"):
        assert failures.classify(word, strict=True) == failures.MISSION, word


def test_tips_outside_face_measures_the_nearer_tip_on_the_trucks_side():
    blades = ((1.0, 1.29, 0.15, 0.22), (1.0, 1.29, -0.22, -0.15))
    # pallet centre 2.0 m ahead, depth 0.8: its entry face at x 1.6, the tips 0.31 outside
    assert RJ.tips_outside_face_m((0.0, 0.0), 0.0, blades, (2.0, 0.0), 0.0, 0.8) == pytest.approx(0.31)
    # the pallet turned round (fork axis either way): the same face
    assert RJ.tips_outside_face_m((0.0, 0.0), 0.0, blades, (2.0, 0.0), math.pi, 0.8) == pytest.approx(0.31)
    # inserted 0.10 past the face: negative
    assert RJ.tips_outside_face_m((0.41, 0.0), 0.0, blades, (2.0, 0.0), 0.0, 0.8) == pytest.approx(-0.10)
    # a yawed truck: the outer corner of the nearer blade decides
    yawed = RJ.tips_outside_face_m((0.0, 0.0), math.radians(5), blades, (2.0, 0.0), 0.0, 0.8)
    corners = [math.cos(math.radians(5)) * 1.29 - math.sin(math.radians(5)) * y for y in (0.15, 0.22, -0.22, -0.15)]
    assert yawed == pytest.approx(1.6 - max(corners))


def test_the_clearance_is_the_largest_one_the_box_check_still_passes():
    assert RJ.clearance_m(lambda c: c > 0.0123) == pytest.approx(0.0123, abs=0.00025)
    assert RJ.clearance_m(lambda c: True) == 0.0
    assert RJ.clearance_m(lambda c: False) == pytest.approx(0.05)
    assert math.isfinite(RJ.clearance_m(lambda c: c > 0.002))


def test_the_sweep_follows_the_insert_path_at_base_link():
    rear = [(0.0, 0.0, 0.0), (0.10, 0.0, 0.0)]
    poses = RJ.sweep_poses(rear, rear_axle_x_m=-0.34, step_m=0.005)
    assert len(poses) == 21
    assert poses[0] == pytest.approx((0.34, 0.0, 0.0)) and poses[-1] == pytest.approx((0.44, 0.0, 0.0))
    turned = RJ.sweep_poses([(1.0, 1.0, math.pi / 2), (1.0, 1.05, math.pi / 2)], rear_axle_x_m=-0.34)
    assert turned[0] == pytest.approx((1.0, 1.34, math.pi / 2))


@pytest.fixture(scope="module")
def insertion():
    return InsertionGeometry.from_urdfs(URDF, ROOT / "sim/models/epal6_pallet/pallet.urdf")


def _pocket_clearance(insertion, lift_m, surface_m=0.14, pitch_deg=0.0):
    """The blades 0.33 m into an EPAL 6 pallet standing on a support at ``surface_m`` (origin at its bottom)."""
    pallet = load_pallet_geometry(EPAL_GEOMETRY)
    tip = max(b[1] for b in read_fork_blades_m(URDF))
    px = tip - 0.33 + pallet.overall_depth_m / 2
    half = math.radians(pitch_deg) / 2
    pq = (math.cos(half), 0.0, math.sin(half), 0.0)
    return RJ.clearance_m(lambda c: bool(insertion.forbidden_contacts(
        (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), lift_m, (px, 0.0, surface_m), pq, clearance_m=c)))


def test_the_pocket_clearance_at_the_surface_and_under_the_ceiling(insertion):
    """At lift = surface the forks clear the EPAL 6 pallet by the heels' 16 mm insertion reserve (its bottom boards
    run between the blades, so a lift a little low meets no pallet box); with the blade tops 1 mm under the stringers
    (lift = surface + c - t0 - 0.001) the check refuses, 3 mm under it passes."""
    assert _pocket_clearance(insertion, 0.14) == pytest.approx(0.017, abs=0.0005)
    assert _pocket_clearance(insertion, 0.14 - 0.011) == pytest.approx(0.017, abs=0.0005)
    assert _pocket_clearance(insertion, 0.14 + 0.0475 - 0.001) < 0.002
    assert _pocket_clearance(insertion, 0.14 + 0.0475 - 0.003) >= 0.002


def test_truth_support_evidence():
    rect = Rectangle(2.0, 0.0, 1.0, 1.0, 0.0)
    assert RJ.support_evidence((2.0, 0.1, 0.141), 0.14, rect) is None
    assert RJ.support_evidence((2.0, 0.1, 0.0), 0.14, rect) == "support_mismatch"
    assert RJ.support_evidence((2.0, 0.6, 0.14), 0.14, rect) == "support_mismatch"  # beside the support
    assert RJ.support_evidence((5.0, 5.0, 0.004), 0.0) is None  # a floor pick: the height only


@pytest.mark.parametrize("pairs, state", [
    ([("/World/Pallet/body", "/World/Forklift/fork_carriage")], "loaded"),
    ([("/World/Forklift/fork_carriage", "/World/Pallet/body")], "loaded"),
    ([("/World/Pallet/body", "/World/Supports/conveyor_a")], "empty"),
    ([("/World/Pallet/body", "/World/GroundPlane/CollisionPlane")], "empty"),
    ([("/World/Pallet/body", "/World/Forklift/fork_carriage"), ("/World/Pallet/body", "/World/Supports/conveyor_b")],
     "unknown"),
    ([("/World/Forklift/base_link", "/World/GroundPlane/CollisionPlane")], "unknown"),
    # a floor whatever its prim is called bears it; another truck body decides nothing
    ([("/World/Pallet/body", "/Environment/Hall/Floor_01")], "empty"),
    ([("/World/Pallet/body", "/World/Forklift/fork_carriage"), ("/World/Pallet/body", "/Environment/Hall/Floor_01")],
     "unknown"),
    ([("/World/Pallet/body", "/World/Forklift/fork_carriage"), ("/World/Pallet/body", "/World/Forklift/base_link")],
     "loaded"),
    ([("/World/Pallet/body", "/World/Forklift/base_link")], "unknown"),
    ([], "unknown"),
    (None, "unknown"),
])
def test_the_forks_load_comes_from_the_contact_pairs(pairs, state):
    assert RJ.fork_load_state(pairs) == state


def test_support_truck_contacts_leave_the_pallet_out():
    pairs = [("/World/Supports/conveyor_a", "/World/Pallet/body"),
             ("/World/Forklift/fork_carriage", "/World/Supports/conveyor_a"),
             ("/World/Supports/rack_deck", "/World/Forklift/base_link")]
    assert RJ.support_truck_pairs(pairs) == {("/World/Forklift/fork_carriage", "/World/Supports/conveyor_a"),
                                             ("/World/Forklift/base_link", "/World/Supports/rack_deck")}
    assert RJ.support_truck_pairs(None) == set()


def test_the_loaded_pallet_sits_where_the_blade_tops_hold_it():
    assert RJ.loaded_on_forks(0.27 - 0.016 - 0.0475, 0.27 - 0.016, 0.0475)
    assert not RJ.loaded_on_forks(0.14, 0.254, 0.0475)  # left on its 0.14 support
    assert not RJ.loaded_on_forks(float("nan"), 0.254, 0.0475)


def test_tilt():
    assert RJ.tilt_rad((1.0, 0.0, 0.0, 0.0)) == pytest.approx(0.0)
    assert RJ.tilt_rad(RJ.yaw_quaternion(1.0)) == pytest.approx(0.0, abs=1e-9)
    half = math.radians(3) / 2
    assert RJ.tilt_rad((math.cos(half), math.sin(half), 0.0, 0.0)) == pytest.approx(math.radians(3))
    assert np.isfinite(RJ.tilt_rad((0.0, 1.0, 0.0, 0.0)))
