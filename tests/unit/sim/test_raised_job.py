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
CALIBRATED_URDF = {}  # the module fixture's copy of URDF as the calibrated base scene was built (tips without mass)


def massless_tip_urdf(src: Path, dst: Path) -> Path:
    """The repository URDF with the fork tips' inertials removed: the URDF the Isaac base scene the sag was calibrated
    on was built from (its manifest sha256 517e8260...)."""
    import re

    text = re.sub(r'<link name="(left|right)_fork_tip">.*?</link>', r'<link name="\1_fork_tip" />', src.read_text(),
                  flags=re.S)
    dst.write_text(text)
    return dst


@pytest.fixture(scope="module", autouse=True)
def _calibrated_urdf(tmp_path_factory):
    model = tmp_path_factory.mktemp("urdf") / "dls08_measured"  # the model's directory names it, as the runner reads
    model.mkdir()
    CALIBRATED_URDF["path"] = massless_tip_urdf(URDF, model / "forklift.urdf")
EPAL_GEOMETRY = ROOT / "config/pallet_geometry_epal6.yaml"
SETTINGS = {"pallet_mass_kg": 4.93, "lift_target_m": 0.20}
BEARING = 0.02  # N s: about 5 % of the EPAL 6's weight over a 1/120 s step


def _load_mass(site, shape, *, setting_kg, engine_kg):
    assert engine_kg is None  # frozen before Isaac: no engine body yet
    return setting_kg, {"pallet_kg": setting_kg, "load_kg": 0.0, "setting_kg": setting_kg}


def _args(**kw):
    base = dict(forklift_urdf=CALIBRATED_URDF["path"], pallet_geometry=EPAL_GEOMETRY,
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


def on(names, root="/World/Forklift"):
    return [f"{root}/{n}" for n in names]


BUILT = {"body_names": ["base_link", "fork_carriage", "left_fork_tip", "right_fork_tip", "front_left_wheel"],
         "masses_kg": [20.1, 1.6, 1.0, 1.0, 0.55], "dof_names": ["fork_lift", "left_steer"],
         "drive_stiffness": [4000.0, 57295.8], "drive_damping": [400.0, 5729.6], "max_efforts": [180.0, 20.0]}


def test_the_sag_calibration_holds_for_the_engine_it_was_measured_on():
    # jobs 24087/24088's plant_backend: the carriage 1.6 kg and the importer's 1.0 kg per fork tip
    lift = ["fork_carriage", "left_fork_tip", "right_fork_tip"]
    assert RJ.sag_calibration_mismatch(BUILT, lift, on(lift)) is None
    assert RJ.sag_calibration_mismatch({**BUILT, "masses_kg": [20.1, 1.6, 0.0001, 0.0001, 0.55]}, lift, on(lift)) == {
        "lift_bodies_kg": pytest.approx(1.6002)}  # tips as the URDF says: a 4000 N/m spring would sit 2 mm off
    assert set(RJ.sag_calibration_mismatch({**BUILT, "drive_stiffness": [3000.0, 57295.8]}, lift, on(lift))) == {
        "stiffness_n_per_m"}
    assert set(RJ.sag_calibration_mismatch({**BUILT, "max_efforts": [90.0, 20.0]}, lift, on(lift))) == {"max_effort_n"}
    assert RJ.sag_calibration_mismatch({"error": "no view"}, lift, on(lift)) == {"unreadable": True}
    assert RJ.sag_calibration_mismatch({**BUILT, "dof_names": ["left_steer", "x"]}, lift, on(lift)) == {"unreadable": True}
    # a body on the lift whose name holds no "fork" counts (Codex A2a sag r2 P2); a missing one is unreadable
    ballast = {**BUILT, "body_names": BUILT["body_names"] + ["lift_ballast"], "masses_kg": BUILT["masses_kg"] + [2.0]}
    assert RJ.sag_calibration_mismatch(ballast, lift, on(lift)) is None  # not below fork_lift: not the lift's
    assert RJ.sag_calibration_mismatch(ballast, lift + ["lift_ballast"], on(lift + ["lift_ballast"])) == {"lift_bodies_kg": pytest.approx(5.6)}
    assert RJ.sag_calibration_mismatch(BUILT, lift + ["lift_ballast"], on(lift + ["lift_ballast"])) == {"unreadable": True}


JOINTS = [("fork_lift", "/F/base_link", "/F/fork_carriage"),
          ("left_fork_tip_fixed", "/F/fork_carriage", "/F/left_fork_tip"),
          ("right_fork_tip_fixed", "/F/fork_carriage", "/F/right_fork_tip"),
          ("rear_left_spin", "/F/base_link", "/F/rear_left_wheel")]


def test_the_scene_s_joints_say_what_the_lift_carries():
    lift = ["fork_carriage", "left_fork_tip", "right_fork_tip"]
    assert RJ.lift_component(JOINTS) == on(lift, "/F")
    # Codex A2a sag r3 P2: tips the scene fixes to base_link are not on the lift, whatever the URDF says
    moved = [("left_fork_tip_fixed", "/F/base_link", "/F/left_fork_tip") if r[0] == "left_fork_tip_fixed" else r
             for r in JOINTS]
    assert RJ.lift_component(moved) == on(["fork_carriage", "right_fork_tip"], "/F")  # differs from the frozen list
    assert RJ.lift_component(JOINTS + [("tie", "/F/left_fork_tip", "/F/base_link")]) is None  # the lift tied to the base
    assert RJ.lift_component(JOINTS + [("pin", "/F/fork_carriage", None)]) is None  # held to the world
    assert RJ.lift_component([r for r in JOINTS if r[0] != "fork_lift"]) is None
    built = {**BUILT}
    assert RJ.sag_calibration_mismatch(built, lift, ["fork_carriage"]) == {
        "stage_lift_bodies": ["fork_carriage"], "lift_bodies": lift}
    assert RJ.sag_calibration_mismatch(built, lift, None) == {"stage_lift_bodies": None, "lift_bodies": lift}


def _truck_stage():
    pytest.importorskip("pxr")  # the USD tests run where pxr is (as test_isaac_chassis_contract); ws1's venv has none
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/F")
    for link in ("base_link", "fork_carriage", "left_fork_tip", "right_fork_tip"):
        UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Xform.Define(stage, f"/World/F/{link}").GetPrim())
    UsdGeom.Xform.Define(stage, "/World/F/fork_carriage/pin_frame")  # a frame inside a link

    def joint(path, kind, b0, b1, enabled=True):
        j = kind.Define(stage, path)
        j.CreateBody0Rel().SetTargets([b0] if b0 else [])
        j.CreateBody1Rel().SetTargets([b1] if b1 else [])
        if not enabled:
            j.CreateJointEnabledAttr(False)

    joint("/World/F/joints/fork_lift", UsdPhysics.PrismaticJoint, "/World/F/base_link", "/World/F/fork_carriage")
    joint("/World/F/joints/left_fork_tip_fixed", UsdPhysics.FixedJoint, "/World/F/fork_carriage",
          "/World/F/left_fork_tip")
    joint("/World/F/joints/right_fork_tip_fixed", UsdPhysics.FixedJoint, "/World/F/fork_carriage",
          "/World/F/right_fork_tip")
    return stage, joint


def test_the_stage_reader_walks_the_usd_joints():
    pytest.importorskip("pxr")
    from pxr import UsdPhysics

    stage, joint = _truck_stage()
    assert RJ.stage_lift_bodies(stage, "/World/F") == on(["fork_carriage", "left_fork_tip", "right_fork_tip"], "/World/F")
    stage.RemovePrim("/World/F/joints/right_fork_tip_fixed")
    joint("/World/F/joints/right_fork_tip_fixed", UsdPhysics.FixedJoint, "/World/F/base_link", "/World/F/right_fork_tip")
    assert RJ.stage_lift_bodies(stage, "/World/F") == on(["fork_carriage", "left_fork_tip"], "/World/F")


@pytest.mark.parametrize("where, b1", [("/World/Constraints/lock", "/World/F/fork_carriage"),  # outside the truck
                                       ("/World/F/joints/lock", "/World/F/fork_carriage/pin_frame")])  # a frame
def test_a_joint_that_locks_the_lift_anywhere_is_seen(where, b1):
    # Codex A2a sag r4 P2-1: the whole stage, a target resolved to its rigid body
    pytest.importorskip("pxr")
    from pxr import UsdGeom, UsdPhysics

    stage, joint = _truck_stage()
    UsdGeom.Xform.Define(stage, "/World/Constraints")
    joint(where, UsdPhysics.FixedJoint, "/World/F/base_link", b1)
    assert RJ.stage_lift_bodies(stage, "/World/F") is None


def test_a_disabled_joint_joins_nothing():
    # Codex A2a sag r4 P2-2: physics:jointEnabled false is no connection
    pytest.importorskip("pxr")
    from pxr import UsdPhysics

    stage, joint = _truck_stage()
    joint("/World/F/joints/lock", UsdPhysics.FixedJoint, "/World/F/base_link", "/World/F/fork_carriage", enabled=False)
    assert RJ.stage_lift_bodies(stage, "/World/F") == on(["fork_carriage", "left_fork_tip", "right_fork_tip"], "/World/F")
    joint("/World/F/joints/pin", UsdPhysics.FixedJoint, None, "/World/F/left_fork_tip")  # to the world
    assert RJ.stage_lift_bodies(stage, "/World/F") is None


def test_the_lift_bodies_are_the_urdf_s_links_below_fork_lift(tmp_path):
    assert RJ.lift_body_masses_kg(URDF) == {"fork_carriage": 1.6, "left_fork_tip": 0.0001, "right_fork_tip": 0.0001}
    assert RJ.lift_body_masses_kg(CALIBRATED_URDF["path"]) == RJ.SAG_CALIBRATED_URDF_LIFT_BODIES_KG
    # a ballast fixed to the carriage under another name is the lift's too
    text = URDF.read_text().replace("</robot>", """  <link name="lift_ballast"><inertial><mass value="2.0"/>
    <inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="ballast_fixed" type="fixed"><parent link="fork_carriage"/><child link="lift_ballast"/></joint>
</robot>""")
    heavy = tmp_path / "forklift.urdf"
    heavy.write_text(text)
    assert RJ.lift_body_masses_kg(heavy)["lift_ballast"] == 2.0


def test_a_tip_link_undeclared_or_with_a_massless_inertial_matches_nothing(tmp_path):
    # Codex A2a sag r7 P2: None is only a declared link without an inertial
    import re

    text = CALIBRATED_URDF["path"].read_text()
    gone = tmp_path / "gone.urdf"
    gone.write_text(text.replace('<link name="right_fork_tip" />', ""))
    assert math.isnan(RJ.lift_body_masses_kg(gone)["right_fork_tip"])
    bare = tmp_path / "bare.urdf"
    bare.write_text(text.replace('<link name="right_fork_tip" />',
                                 '<link name="right_fork_tip"><inertial><origin xyz="0 0 0"/></inertial></link>'))
    assert math.isnan(RJ.lift_body_masses_kg(bare)["right_fork_tip"])
    assert re.search(r'<link name="right_fork_tip" />', text)


def test_a_lift_other_than_the_calibrated_one_is_refused_before_isaac(scenes, monkeypatch):
    monkeypatch.setattr(RJ, "lift_body_masses_kg", lambda urdf: {**RJ.SAG_CALIBRATED_URDF_LIFT_BODIES_KG,
                                                                 "lift_ballast": 2.0})
    with pytest.raises(RJ.RaisedJobRefused) as info:
        _freeze(scenes["conveyor_raised"])
    assert info.value.reason == "surface_unsupported:sag_calibration"
    assert info.value.detail["urdf_lift_bodies_kg"]["lift_ballast"] == 2.0
    monkeypatch.setattr(RJ, "lift_body_masses_kg", lambda urdf: {**RJ.SAG_CALIBRATED_URDF_LIFT_BODIES_KG,
                                                                 "fork_carriage": 2.0})
    with pytest.raises(RJ.RaisedJobRefused) as info:
        _freeze(scenes["conveyor_raised"])
    assert info.value.reason == "surface_unsupported:sag_calibration"


def test_the_frozen_record_names_the_lift_bodies(scenes):
    _, record = _freeze(scenes["conveyor_raised"])
    assert record["lift_bodies"] == ["fork_carriage", "left_fork_tip", "right_fork_tip"]


def test_the_runner_checks_the_engine_against_the_calibration_on_a_raised_job_only():
    source = (ROOT / "sim/isaac/run_transport.py").read_text()
    block = source[source.index('state["plant_backend"] = {"error": repr(exc_)}'):][:900]
    assert 'if getattr(args, "lift_plan", None) is not None:' in block
    assert 'state["sag_calibration"] = raised_job.sag_calibration_record(' in block
    assert 'state["plant_backend"], args.lift_plan_record["lift_bodies"],' in block
    assert 'raised_job.stage_lift_bodies(stage, "/World/Forklift"))' in block
    assert 'print("SAG_CALIBRATION " + record_json(state["sag_calibration"]), flush=True)' in block
    assert 'require(state["sag_calibration_mismatch"] is None, "surface:sag_calibration")' in block


def test_a_floor_job_freezes_nothing(scenes):
    assert _freeze(None) == (None, None)
    assert _freeze(scenes["conveyor"]) == (None, None)
    # the stage-1 refusals are a raised job's only: a floor job keeps every option it had
    assert _freeze(scenes["conveyor"], _args(near_tracking=True, live=True, pocket_check=True)) == (None, None)


def test_conveyor_raised_carries_at_0_27(scenes):
    plan, record = _freeze(scenes["conveyor_raised"])
    assert not plan.floor and plan.pick_m == pytest.approx(0.13) and plan.drop_m == pytest.approx(0.13)
    assert plan.carry_command_m == pytest.approx(0.27)  # the stroke's end less the margin (plan 4.1)
    # Isaac's calibrated sag (A2a smoke): 9.46 mm empty, 22.06 mm with EPAL 6
    assert plan.sag_empty_m == pytest.approx(3.70 * 9.81 / 3838) == pytest.approx(0.00945, abs=2e-4)
    assert plan.sag_loaded_m == pytest.approx((3.70 + 4.93) * 9.81 / 3838) == pytest.approx(0.02205, abs=2e-4)
    assert plan.rise_pick_m == pytest.approx(0.27 - plan.sag_loaded_m - (0.13 + 0.0475))  # 0.0704 (plan 2.2)
    assert plan.contact_offset_m == pytest.approx(0.0475)
    assert record["pick_source"] == "scene_support:conveyor_a" and record["drop_source"] == "scene_support:conveyor_b"
    assert record["shape"] == "epal6" and record["load_kg"] == pytest.approx(4.93)
    json.dumps(record)  # the result keeps it


def test_aisle_rack_level_picks_off_the_floor_and_carries_for_the_deck(scenes):
    plan, record = _freeze(scenes["aisle_rack_level"])
    assert plan.pick_m == 0.0 and plan.drop_m == pytest.approx(0.13) and plan.pick_command_m == 0.0
    assert plan.carry_command_m == pytest.approx(0.13 + 0.0475 + plan.sag_loaded_m + 0.065)  # 0.2646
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
    assert info.value.detail["max_surface_m"] == pytest.approx(0.27 - (3.70 + 4.93) * 9.81 / 3838 - 0.0475 - 0.065)  # 0.1355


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
    (dict(use_perception=True, recognition="far", slam_feedback=Path("s"), near_capture_expected="on",
          repeat_captures=2), "surface_unsupported:repeat_captures"),
    (dict(use_perception=True, recognition="far", slam_feedback=Path("s"), near_capture_expected="on",
          near_recapture_gap_m=1.0), "surface_unsupported:near_recapture"),
])
def test_stage_1_refuses_the_combinations_before_isaac(scenes, change, reason):
    with pytest.raises(RJ.RaisedJobRefused) as info:
        _freeze(scenes["conveyor_raised"], _args(**change))
    assert info.value.reason == reason


def test_a_floor_job_beside_supports_is_refused(scenes, tmp_path):
    # Codex A2a r1 P2-7: stage 1 builds and checks supports only for a raised job
    record = tool.scene_record("conveyor_raised", tool.surface_scenes()["conveyor_raised"])
    record.pop("surfaces")
    path = tmp_path / "floor_beside.json"
    path.write_text(json.dumps(record))
    with pytest.raises(RJ.RaisedJobRefused) as info:
        _freeze(load_scene(path))
    assert info.value.reason == "surface_unsupported:floor_job_supports"


def test_a_planned_load_isaac_does_not_build_is_refused(scenes):
    # Codex A2a r1 P2-5: Isaac's pallet carries the setting's mass only
    def heavier(site, shape, *, setting_kg, engine_kg):
        return setting_kg + 1.0, {}

    with pytest.raises(RJ.RaisedJobRefused) as info:
        RJ.freeze(_args(), SETTINGS, scenes["conveyor_raised"], site_loads=Path("unused"), load_mass=heavier)
    assert info.value.reason == "surface_unsupported:load_mass"
    assert info.value.detail == {"planned_kg": pytest.approx(5.93), "isaac_pallet_kg": pytest.approx(4.93)}


def test_isaacs_read_of_the_scene_must_hold_the_frozen_supports(scenes, tmp_path):
    # Codex A2a r1 P2-6
    _, record = _freeze(scenes["conveyor_raised"])
    assert RJ.scene_matches(record, scenes["conveyor_raised"])
    moved = tool.scene_record("conveyor_raised", tool.surface_scenes()["conveyor_raised"])
    moved["supports"][1]["x_m"] += 0.3  # same height, another place
    path = tmp_path / "moved.json"
    path.write_text(json.dumps(moved))
    assert not RJ.scene_matches(record, load_scene(path))


def test_the_refusal_words_are_registered():
    from forklift_core.mission import failures

    for word in ("surface_unsupported:session", "surface_unsupported:perception", "surface_too_high",
                 "surface:support_mismatch", "recovery_required:withdraw_contact", "recovery_required:support_contact",
                 "recovery_required:contacts_unreadable", "surface:scene_changed", "surface_unsupported:load_mass",
                 "surface_unsupported:floor_job_supports"):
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
    # each pair as a persisting contact pushing the pallet straight up, well over the threshold
    contacts = None if pairs is None else [RJ.Contact(a, b, "persist", up(a)) for a, b in pairs]
    assert RJ.fork_load_state(contacts, min_bearing_ns=BEARING) == state


def up(actor0, z=0.3):
    """The header impulse that pushes the pallet up by ``z`` (``push_on``: the impulse on actor0, its negative on
    actor1)."""
    return (0.0, 0.0, z if actor0.startswith("/World/Pallet") else -z)


def test_only_a_present_bearing_contact_decides_the_load():
    # Codex A2a r1 P2-1: a lost event is no contact, a carriage side grazing the pallet bears nothing
    pallet, carriage, support = "/World/Pallet/body", "/World/Forklift/fork_carriage", "/World/Supports/conveyor_a"
    up_ = up(pallet)
    assert RJ.fork_load_state([RJ.Contact(pallet, carriage, "lost", up_)], min_bearing_ns=BEARING) == "unknown"
    assert RJ.fork_load_state([RJ.Contact(pallet, carriage, "found", up_)], min_bearing_ns=BEARING) == "loaded"
    side = RJ.Contact(pallet, carriage, "persist", (0.3, 0.1, 0.05))  # mostly horizontal
    assert RJ.fork_load_state([side], min_bearing_ns=BEARING) == "unknown"
    weak = RJ.Contact(pallet, carriage, "persist", (0.0, 0.0, BEARING / 2))
    assert RJ.fork_load_state([weak], min_bearing_ns=BEARING) == "unknown"
    # on its support with a carriage side touching it: a transfer, not empty
    assert RJ.fork_load_state([RJ.Contact(pallet, support, "persist", up_), side], min_bearing_ns=BEARING) == "unknown"
    # a lost carriage contact beside a bearing support: empty
    assert RJ.fork_load_state([RJ.Contact(pallet, support, "persist", up_), RJ.Contact(pallet, carriage, "lost", up_)],
                              min_bearing_ns=BEARING) == "empty"
    # the actor order flips the header's sign: the push on the pallet decides
    assert RJ.fork_load_state([RJ.Contact(carriage, pallet, "persist", (0.0, 0.0, -0.3))],
                              min_bearing_ns=BEARING) == "loaded"
    # Codex A2a r2 P2-1: a blade pressing the pallet down (either actor order) bears nothing
    for a, b in ((pallet, carriage), (carriage, pallet)):
        assert RJ.fork_load_state([RJ.Contact(a, b, "persist", up(a, -0.3))], min_bearing_ns=BEARING) == "unknown"
    assert RJ.push_on(RJ.Contact(pallet, carriage, "persist", (0.1, 0.0, 0.3)), True) == (0.1, 0.0, 0.3)
    assert RJ.push_on(RJ.Contact(carriage, pallet, "persist", (0.1, 0.0, 0.3)), False) == (-0.1, -0.0, -0.3)


def test_the_bearing_threshold_is_a_share_of_the_pallets_weight_over_a_physics_step():
    assert RJ.min_bearing_impulse_ns(4.93, 1 / 120) == pytest.approx(0.05 * 4.93 * 9.81 / 120)


def test_support_truck_contacts_leave_the_pallet_out():
    pairs = [RJ.Contact("/World/Supports/conveyor_a", "/World/Pallet/body"),
             RJ.Contact("/World/Forklift/fork_carriage", "/World/Supports/conveyor_a"),
             RJ.Contact("/World/Supports/rack_deck", "/World/Forklift/base_link"),
             RJ.Contact("/World/Supports/rack_deck", "/World/Forklift/rear_left_wheel", "lost")]
    assert RJ.support_truck_pairs(pairs) == {("/World/Forklift/fork_carriage", "/World/Supports/conveyor_a"),
                                             ("/World/Forklift/base_link", "/World/Supports/rack_deck")}
    assert RJ.support_truck_pairs(None) == set()


def test_the_support_contact_record_splits_runs_and_counts_unreadable_steps():
    rec = {"pairs": [], "unreadable_steps": 0}
    touch = [RJ.Contact("/World/Forklift/fork_carriage", "/World/Supports/conveyor_a")]
    for tick, phase in ((10, "insert"), (11, "insert"), (12, "lift")):
        RJ.note_support_contacts(rec, touch, tick=tick, t=tick / 120, phase=phase)
    RJ.note_support_contacts(rec, [], tick=13, t=13 / 120, phase="lift")
    RJ.note_support_contacts(rec, None, tick=14, t=14 / 120, phase="lift")
    RJ.note_support_contacts(rec, touch, tick=20, t=20 / 120, phase="transport")  # a second, separate touch
    rows = rec["pairs"]
    assert [(r["steps"], r["phases"]) for r in rows] == [(3, ["insert", "lift"]), (1, ["transport"])]
    assert rows[0]["t0"] == pytest.approx(10 / 120) and rows[0]["t1"] == pytest.approx(12 / 120)
    assert rec["unreadable_steps"] == 1


def test_the_contact_verdict_needs_no_support_contact_and_every_report_read():
    assert RJ.contact_verdict({"pairs": [], "unreadable_steps": 0}) is None
    # causes: a raised job's failure ends recovery_required:<cause> (Codex A2a r2 P2-5)
    assert RJ.contact_verdict({"pairs": [{"body": "b"}], "unreadable_steps": 0}) == "support_contact"
    assert RJ.contact_verdict({"pairs": [], "unreadable_steps": 3}) == "contacts_unreadable"


class _Plant:
    def __init__(self, fail=None):
        self.calls, self.fail = [], fail

    def zero_wheels(self):
        if self.fail == "wheels":
            raise RuntimeError("no physics view")
        self.calls.append(("zero_wheels",))

    def hold_lift(self, position):
        self.calls.append(("hold_lift", position))


class _Core:
    def __init__(self, state, end=None, fail=False):
        self.state, self.end, self.fail = state, end, fail

    def raised_end_hold(self, t, cause):
        if self.fail:
            raise RuntimeError("lift reading failed")
        return self.state.setdefault("raised_end", self.end or {"cause": cause, "time_s": t, "hold_command_m": 0.254})


def test_the_end_boundary_stops_the_wheels_and_applies_the_hold():
    # plan 2.5 (Codex A2a r1 P1): a scene check's exception and a spent loop budget alike
    for cause in ("Truck body over support conveyor_b", "Mission exceeded simulation time budget"):
        state, plant = {}, _Plant()
        end = RJ.end_boundary(_Core(state), plant, state, lambda: 31.5, cause)
        assert plant.calls == [("zero_wheels",), ("hold_lift", 0.254)]
        assert end is state["raised_end"] and end["cause"] == cause and end["boundary"] == "runner"
        assert end["applied"] == {"wheels_zero": True, "lift_hold_m": 0.254}


def test_the_end_boundary_with_no_hold_and_with_failures_still_stops_what_it_can():
    state, plant = {}, _Plant()
    end = RJ.end_boundary(_Core(state, {"cause": "lift_timeout", "hold_command_m": None}), plant, state,
                          lambda: 1.0, "recovery_required:lift_timeout")
    assert plant.calls == [("zero_wheels",)] and end["applied"]["lift_hold_m"] is None
    assert end["cause"] == "lift_timeout"  # the core's own record kept
    state, plant = {}, _Plant(fail="wheels")
    end = RJ.end_boundary(_Core(state, fail=True), plant, state, lambda: 1.0, "boom")
    assert "hold_error" in end and "wheels_error" in end["applied"] and plant.calls == []


def test_the_loaded_pallet_sits_where_the_blade_tops_hold_it():
    assert RJ.loaded_on_forks(0.27 - 0.016 - 0.0475, 0.27 - 0.016, 0.0475)
    assert not RJ.loaded_on_forks(0.14, 0.254, 0.0475)  # left on its 0.14 support
    assert not RJ.loaded_on_forks(float("nan"), 0.254, 0.0475)


def test_the_blades_footprints_against_a_support_rectangle():
    blades = [(0.0, 0.5, -0.2, -0.15), (0.0, 0.5, 0.15, 0.2)]
    rect = Rectangle(1.0, 0.0, 0.4, 1.0, 0.0)  # its near edge at x 0.8
    assert RJ.blades_outside_rect_m((0.0, 0.0), 0.0, blades, rect) == pytest.approx(0.3)
    assert RJ.blades_outside_rect_m((0.4, 0.0), 0.0, blades, rect) == pytest.approx(-0.05)  # under it: the smaller overlap, its width
    assert RJ.blades_outside_rect_m((0.0, 1.0), 0.0, blades, rect) == pytest.approx(math.hypot(0.3, 0.8 - 0.5))
    # Codex A2a r2 P2-2: the measured blades (x 0.59-0.95) with a narrow support under one blade's middle, x
    # 0.68-0.76: the tips are 0.19 m past it, the blade still meets it coming down
    measured = read_fork_blades_m(URDF)
    x0, x1, y0, y1 = measured[0]
    under = Rectangle(0.72, (y0 + y1) / 2, 0.08, 0.30, 0.0)
    assert RJ.blades_outside_rect_m((0.0, 0.0), 0.0, measured, under) < 0.0
    # the same support 0.10 m clear of the blade's side: kept off
    beside = Rectangle(0.72, y1 + 0.10 + 0.15 if y1 > 0 else y0 - 0.10 - 0.15, 0.08, 0.30, 0.0)
    assert RJ.blades_outside_rect_m((0.0, 0.0), 0.0, [measured[0]], beside) == pytest.approx(0.10)


def test_the_stand_judges_the_face_and_the_supports_each_on_its_own():
    # Codex A2a r3 P2: tips 0.10 m outside the face with a support 0.03 m beside a blade stands; a blade over a
    # support or within the clearance of one does not
    assert RJ.stand_tips_m(0.10, [0.03, 0.8]) == pytest.approx(0.10)
    assert RJ.stand_tips_m(0.10, [0.01]) == pytest.approx(0.01)
    assert RJ.stand_tips_m(0.10, [-0.02]) == pytest.approx(-0.02)
    assert RJ.stand_tips_m(0.04, [0.5]) == pytest.approx(0.04)  # the face's own shortfall
    assert math.isnan(RJ.stand_tips_m(0.10, [float("nan")]))
    assert RJ.stand_tips_m(0.10, []) == pytest.approx(0.10)


Z_TRAVEL = dict(z_lo_m=0.0275, z_hi_m=0.0525 + 0.28)  # the measured blades' bottom at lift 0, top at the stroke's end


def _sampled_gap(base_xyz, q, blades, rect, top_m, n=41):
    """An independent oracle: the blades' swept volume sampled on a grid, the points at or under the support's top in
    world height, their smallest distance outside the rectangle (negative inside, by the nearer edge)."""
    r = RJ._rotation_wxyz(q)
    c, s_ = math.cos(rect.yaw_rad), math.sin(rect.yaw_rad)
    best = math.inf
    for x0, x1, y0, y1 in blades:
        for x in np.linspace(x0, x1, n):
            for y in np.linspace(y0, y1, 9):
                for z in np.linspace(Z_TRAVEL["z_lo_m"], Z_TRAVEL["z_hi_m"], n):
                    w = np.asarray(base_xyz) + r @ np.array([x, y, z])
                    if w[2] > top_m:
                        continue
                    u = (w[0] - rect.x_m) * c + (w[1] - rect.y_m) * s_
                    v = -(w[0] - rect.x_m) * s_ + (w[1] - rect.y_m) * c
                    du, dv = abs(u) - rect.length_m / 2, abs(v) - rect.width_m / 2
                    d = math.hypot(max(du, 0.0), max(dv, 0.0)) if (du > 0 or dv > 0) else max(du, dv)
                    best = min(best, d)
    return best


def test_the_blade_sweep_gap_follows_the_bodys_pose_cut_at_the_supports_world_top():
    # Codex A2a r4 P2, r5 P2-1: level, the sweep is the 2D footprint; tilted, the part of the travel at or under the
    # support's top in world height, with the body's origin height
    measured = read_fork_blades_m(URDF)
    x0, x1, y0, y1 = measured[1] if measured[1][2] > 0 else measured[0]  # the +y blade
    beside = Rectangle((x0 + x1) / 2, y1 + 0.0155 + 0.15, x1 - x0, 0.30, 0.0)  # 15.5 mm off its side
    level = RJ.blade_sweep_gap_m((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), measured, beside, 0.14, **Z_TRAVEL)
    assert level == pytest.approx(RJ.blades_outside_rect_m((0.0, 0.0), 0.0, measured, beside))
    assert level == pytest.approx(0.0155)
    half = math.radians(5) / 2
    rolled = (math.cos(half), -math.sin(half), 0.0, 0.0)  # a roll that tips the base-frame z towards +y
    for base in ((0.0, 0.0, 0.0), (0.0, 0.0, 0.04)):  # r5's case: the body's origin 40 mm up
        gap = RJ.blade_sweep_gap_m(base, rolled, measured, beside, 0.14, **Z_TRAVEL)
        assert gap == pytest.approx(_sampled_gap(base, rolled, measured, beside, 0.14), abs=2e-4)
    assert RJ.blade_sweep_gap_m((0.0, 0.0, 0.04), rolled, measured, beside, 0.14, **Z_TRAVEL) > RJ.blade_sweep_gap_m(
        (0.0, 0.0, 0.0), rolled, measured, beside, 0.14, **Z_TRAVEL)  # less of the blade comes down to the top
    gap0 = RJ.blade_sweep_gap_m((0.0, 0.0, 0.0), rolled, measured, beside, 0.14, **Z_TRAVEL)
    assert RJ.stand_tips_m(0.10, [gap0]) < 0.05  # the stand refuses it
    # a yaw turns the footprint as the 2D one does; a blade wholly above a low support never meets it
    assert RJ.blade_sweep_gap_m((0.3, 0.1, 0.0), RJ.yaw_quaternion(0.2), measured, beside, 0.14,
                                **Z_TRAVEL) == pytest.approx(RJ.blades_outside_rect_m((0.3, 0.1), 0.2, measured, beside))
    assert RJ.blade_sweep_gap_m((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), measured, beside, 0.01, **Z_TRAVEL) == math.inf
    # a blade over the support overlaps it
    over = Rectangle((x0 + x1) / 2, (y0 + y1) / 2, 0.1, 0.1, 0.0)
    assert RJ.blade_sweep_gap_m((0.0, 0.0, 0.0), rolled, measured, over, 0.14, **Z_TRAVEL) < 0.0


def test_a_cut_that_collapses_to_a_segment_across_a_support_overlaps_it():
    # Codex A2a r6 P2-1: both ends outside, the segment through it
    sq = RJ._corners(0.77, 0.0, 0.08, 0.2, 0.0)
    assert RJ._gap_to_polygon([(0.59, 0.0), (0.95, 0.0)], sq) < 0.0 or RJ._gap_to_polygon(
        [(0.59, 0.0), (0.95, 0.0)], sq) == 0.0
    assert math.copysign(1.0, RJ._gap_to_polygon([(0.59, 0.0), (0.95, 0.0)], sq)) < 0  # -0.0: overlapping
    assert RJ._gap_to_polygon([(0.59, 0.3), (0.95, 0.3)], sq) == pytest.approx(0.2)  # beside it
    assert RJ._gap_to_polygon([(0.5, 0.0)], sq) == pytest.approx(0.23)


def test_the_tick_margin_covers_the_motion_until_the_next_check():
    # Codex A2a r6 P2-2: standing, the margin; moving 0.29 m/s sideways and rolling 0.73 rad/s, far more
    assert RJ.tick_sweep_margin_m((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0, 1 / 120) == RJ.SUPPORT_TICK_MARGIN_M
    need = RJ.tick_sweep_margin_m((0.0, 0.29, 0.0), (0.73, 0.0, 0.0), 1.0, 1 / 120)
    assert need == pytest.approx(0.003 + (0.29 + 0.73) / 120)
    assert not 0.0031 >= need
    assert math.isnan(RJ.tick_sweep_margin_m((float("nan"), 0, 0), (0, 0, 0), 1.0, 0.01))
    measured = read_fork_blades_m(URDF)
    assert RJ.blade_reach_m(measured, 0.3325) == pytest.approx(
        max(math.sqrt(x * x + y * y + 0.3325 ** 2) for b in measured for x in b[:2] for y in b[2:]))


def test_a_blade_just_above_a_support_counts_once_the_cut_is_raised_by_the_margin():
    # Codex A2a r7 P2: blade bottom 33.5 mm over a support whose top is 33.3 mm, right under it -- cut at the top it is
    # clear (inf), cut at top + margin it overlaps
    measured = read_fork_blades_m(URDF)
    x0, x1, y0, y1 = measured[0]
    under = Rectangle((x0 + x1) / 2, (y0 + y1) / 2, 0.1, 0.1, 0.0)
    level = (1.0, 0.0, 0.0, 0.0)
    z = dict(z_lo_m=0.0335, z_hi_m=0.0335 + 0.025 + 0.28)
    assert RJ.blade_sweep_gap_m((0.0, 0.0, 0.0), level, measured, under, 0.0333, **z) == math.inf
    assert RJ.blade_sweep_gap_m((0.0, 0.0, 0.0), level, measured, under, 0.0333 + 0.004, **z) < 0.0


def test_polygon_gap():
    sq = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    assert RJ.polygon_gap_m(sq, [(x + 1.5, y) for x, y in sq]) == pytest.approx(0.5)
    assert RJ.polygon_gap_m(sq, [(x + 0.8, y + 0.9) for x, y in sq]) == pytest.approx(-0.1)
    assert RJ.polygon_gap_m(sq, [(x + 2.0, y + 2.0) for x, y in sq]) == pytest.approx(math.sqrt(2))


def test_with_yaw_keeps_the_tilt_and_turns_the_heading():
    half = math.radians(3) / 2
    pitched = RJ._q_mul(RJ.yaw_quaternion(0.7), (math.cos(half), 0.0, math.sin(half), 0.0))
    turned = RJ.with_yaw(pitched, -0.4)
    assert RJ.tilt_rad(turned) == pytest.approx(math.radians(3))
    r = RJ._rotation_wxyz(turned)
    assert math.atan2(r[1, 0], r[0, 0]) == pytest.approx(-0.4)
    assert np.allclose(RJ.with_yaw(RJ.yaw_quaternion(1.2), 0.3), RJ.yaw_quaternion(0.3))


def test_tilt():
    assert RJ.tilt_rad((1.0, 0.0, 0.0, 0.0)) == pytest.approx(0.0)
    assert RJ.tilt_rad(RJ.yaw_quaternion(1.0)) == pytest.approx(0.0, abs=1e-9)
    half = math.radians(3) / 2
    assert RJ.tilt_rad((math.cos(half), math.sin(half), 0.0, 0.0)) == pytest.approx(math.radians(3))
    assert np.isfinite(RJ.tilt_rad((0.0, 1.0, 0.0, 0.0)))


def test_a_body_of_the_same_name_elsewhere_is_another_body():
    # Codex A2a sag r5 P2-1: the truck's tip fixed to the base, a tool's right_fork_tip on the lift -- full paths differ
    pytest.importorskip("pxr")
    from pxr import UsdGeom, UsdPhysics

    stage, joint = _truck_stage()
    stage.RemovePrim("/World/F/joints/right_fork_tip_fixed")
    joint("/World/F/joints/right_fork_tip_fixed", UsdPhysics.FixedJoint, "/World/F/base_link", "/World/F/right_fork_tip")
    UsdGeom.Xform.Define(stage, "/World/Tool")
    UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Xform.Define(stage, "/World/Tool/right_fork_tip").GetPrim())
    joint("/World/Tool/fix", UsdPhysics.FixedJoint, "/World/F/fork_carriage", "/World/Tool/right_fork_tip")
    bodies = RJ.stage_lift_bodies(stage, "/World/F")
    assert "/World/Tool/right_fork_tip" in bodies
    lift = ["fork_carriage", "left_fork_tip", "right_fork_tip"]
    assert RJ.sag_calibration_mismatch(BUILT, lift, bodies, root="/World/F") is not None
    assert RJ.sag_calibration_mismatch(BUILT, lift, on(lift, "/World/F"), root="/World/F") is None


@pytest.mark.parametrize("target", ["/World/F/fork_carriage/deleted_frame", "/World/F/fork_carriage/pin_frame.lockAttr"])
def test_a_target_that_is_no_prim_is_the_world(target):
    # Codex A2a sag r9 P2: a deleted frame or a property path is no body -- UsdPhysics reads the joint to the world
    pytest.importorskip("pxr")
    from pxr import UsdPhysics

    stage, joint = _truck_stage()
    from pxr import Sdf

    stage.GetPrimAtPath("/World/F/fork_carriage/pin_frame").CreateAttribute("lockAttr", Sdf.ValueTypeNames.Bool)
    stage.RemovePrim("/World/F/joints/right_fork_tip_fixed")
    joint("/World/F/joints/right_fork_tip_fixed", UsdPhysics.FixedJoint, target, "/World/F/right_fork_tip")
    bodies = RJ.stage_lift_bodies(stage, "/World/F")  # the right tip is held to the world, not carried
    assert bodies == ["/World/F/fork_carriage", "/World/F/left_fork_tip"]
    names = ["fork_carriage", "left_fork_tip", "right_fork_tip"]
    assert RJ.sag_calibration_mismatch(BUILT, names, bodies, root="/World/F") is not None


def test_a_joint_with_several_body_targets_voids_the_read():
    # Codex A2a sag r5 P2-2: more than one target is against the asset rules, not an empty (world) relationship
    pytest.importorskip("pxr")
    from pxr import UsdPhysics

    stage, _ = _truck_stage()
    lock = UsdPhysics.FixedJoint.Define(stage, "/World/Constraints_lock")
    lock.CreateBody0Rel().SetTargets(["/World/F/base_link"])
    lock.CreateBody1Rel().SetTargets(["/World/F/fork_carriage", "/World/F/base_link"])
    assert RJ.stage_lift_bodies(stage, "/World/F") is None


def test_the_repository_urdf_with_its_0_1_g_tips_is_another_build(scenes):
    # the engine would carry 1.6002 kg, not the calibrated 3.6: refused before Isaac
    with pytest.raises(RJ.RaisedJobRefused) as info:
        _freeze(scenes["conveyor_raised"], _args(forklift_urdf=URDF))
    assert info.value.reason == "surface_unsupported:sag_calibration"


# ---- the stage rules without pxr (lead 2026-12-04: they run on ws1, where the USD tests above skip) ----

R = RJ.JointRecord
RIGID = {"/World/F/base_link", "/World/F/fork_carriage", "/World/F/left_fork_tip", "/World/F/right_fork_tip"}
TRUCK = [R("/World/F/joints/fork_lift", True, ("/World/F/base_link",), ("/World/F/fork_carriage",)),
         R("/World/F/joints/left_fork_tip_fixed", True, ("/World/F/fork_carriage",), ("/World/F/left_fork_tip",)),
         R("/World/F/joints/right_fork_tip_fixed", True, ("/World/F/fork_carriage",), ("/World/F/right_fork_tip",))]
LIFT = ["/World/F/fork_carriage", "/World/F/left_fork_tip", "/World/F/right_fork_tip"]


def test_the_joint_rules_read_the_calibrated_truck():
    assert RJ.lift_bodies_from_joints(TRUCK, RIGID, "/World/F") == LIFT
    assert RJ.lift_bodies_from_joints(TRUCK[1:], RIGID, "/World/F") is None  # no lift joint
    assert RJ.lift_bodies_from_joints(TRUCK + [R("/World/G/joints/fork_lift", True, (), ())], RIGID, "/World/F") == LIFT
    two = TRUCK + [R("/World/F/other/fork_lift", True, ("/World/F/base_link",), ("/World/F/left_fork_tip",))]
    assert RJ.lift_bodies_from_joints(two, RIGID, "/World/F") is None  # two lift joints under the truck


@pytest.mark.parametrize("lock", [
    R("/World/F/joints/right_fork_tip_fixed", True, (None,), ("/World/F/right_fork_tip",)),  # a target that is no prim
    R("/World/Constraints/lock", True, ("/World/F/base_link",), ("/World/F/fork_carriage",)),  # outside the truck
    R("/World/F/joints/lock", True, ("/World/F/base_link",), ("/World/F/fork_carriage/pin_frame",)),  # a frame
    R("/World/F/joints/pin", True, (), ("/World/F/left_fork_tip",)),  # to the world
])
def test_the_joint_rules_see_a_lock_anywhere(lock):
    assert RJ.lift_bodies_from_joints(TRUCK + [lock], RIGID, "/World/F") is None


def test_the_joint_rules_skip_a_disabled_joint_and_refuse_several_targets():
    off = R("/World/F/joints/lock", False, ("/World/F/base_link",), ("/World/F/fork_carriage",))
    assert RJ.lift_bodies_from_joints(TRUCK + [off], RIGID, "/World/F") == LIFT
    many = R("/World/Constraints/lock", True, ("/World/F/base_link",), ("/World/F/fork_carriage", "/World/F/base_link"))
    assert RJ.lift_bodies_from_joints(TRUCK + [many], RIGID, "/World/F") is None


def test_the_joint_rules_keep_full_paths():
    moved = [TRUCK[0], TRUCK[1],
             R("/World/F/joints/right_fork_tip_fixed", True, ("/World/F/base_link",), ("/World/F/right_fork_tip",)),
             R("/World/Tool/fix", True, ("/World/F/fork_carriage",), ("/World/Tool/right_fork_tip",))]
    bodies = RJ.lift_bodies_from_joints(moved, RIGID | {"/World/Tool/right_fork_tip"}, "/World/F")
    assert bodies == ["/World/F/fork_carriage", "/World/F/left_fork_tip", "/World/Tool/right_fork_tip"]
    names = ["fork_carriage", "left_fork_tip", "right_fork_tip"]
    assert RJ.sag_calibration_mismatch(BUILT, names, bodies, root="/World/F") is not None


def test_the_start_up_record_says_what_was_compared():
    names = ["fork_carriage", "left_fork_tip", "right_fork_tip"]
    record = RJ.sag_calibration_record(BUILT, names, on(names))
    assert record["mismatch"] is None and record["stage_lift_bodies"] == on(names) == record["lift_bodies"]
    assert record["engine"] == {"lift_bodies_kg": pytest.approx(3.6), "stiffness_n_per_m": 4000.0, "damping": 400.0,
                                "max_effort_n": 180.0}
    assert record["calibrated"] == RJ.SAG_CALIBRATED_ENGINE
    json.dumps(record)  # the log line and the result keep it
    bad = RJ.sag_calibration_record({**BUILT, "masses_kg": [20.1, 1.6, 0.0001, 0.0001, 0.55]}, names, on(names))
    assert bad["mismatch"] == {"lift_bodies_kg": pytest.approx(1.6002)}
    assert RJ.sag_calibration_record({"error": "x"}, names, on(names))["engine"] is None
